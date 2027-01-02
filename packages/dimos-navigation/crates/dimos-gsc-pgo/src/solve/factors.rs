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

//! The solve's other inputs: world-position fixes (`add_coordinate_factor`) and landmark sightings.

use crate::candidates::landmark_proposal::LandmarkSightingRecord;
use crate::gsc_pgo::GscPgo;
use crate::mat3::{self, Mat3, Vec3};
use crate::solve::landmarks::LandmarkSighting;
use crate::solve::world_positions::PositionPrior;

/// The odometry from a keyframe to a later or earlier time: raw rotation, translation (level frame), tilt, error estimate variances.
pub(crate) struct KeyframeGap {
    pub(crate) keyframe: usize,
    pub(crate) rotation: Mat3,
    pub(crate) translation: Vec3,
    pub(crate) tilt: Mat3,
    pub(crate) turn_variances: [f64; 3],
    pub(crate) shift_variances: [f64; 3],
}

impl GscPgo {
    /// A sensor's position in world frame `frame` at `time` (mount `lever`, covariance m²): a prior on the nearest keyframe.
    pub fn add_coordinate_factor(
        &mut self,
        time: f64,
        frame: u32,
        lever: Vec3,
        position: Vec3,
        covariance: Mat3,
    ) {
        self.world_positions
            .push((time, frame, lever, position, covariance));
    }
    /// Landmark `landmark` (any caller id) seen at `time`: body-frame pose, 6x6 `information` (0 = unknown), `inlier_probability` (`LandmarkSighting`).
    pub fn add_landmark_factor(
        &mut self,
        time: f64,
        landmark: u64,
        rotation: Mat3,
        position: Vec3,
        information: [[f64; 6]; 6],
        inlier_probability: f64,
    ) {
        self.landmark_sightings.push((
            time,
            landmark,
            rotation,
            position,
            information,
            inlier_probability,
        ));
    }
    /// As `add_landmark_factor` (its arguments as one record), but a later call with the same `sighting` replaces its factor instead of adding another.
    pub fn replace_landmark_factor(&mut self, sighting: u64, record: LandmarkSightingRecord) {
        match self.landmark_sighting_index.get(&sighting) {
            // in place, so the sightings already placed (`sightings_placed`) keep their indices
            Some(&index) => {
                self.landmark_sightings[index] = record;
                self.landmark_sighting_replaced = true;
            }
            None => {
                self.landmark_sighting_index
                    .insert(sighting, self.landmark_sightings.len());
                self.landmark_sightings.push(record);
            }
        }
    }
    /// The newest adopted solve's landmark sightings (in it, kept) and the landmark ids left out as their sightings disagree.
    pub fn sighting_report(&self) -> ((usize, usize), Vec<u64>) {
        (
            self.sightings_solved,
            self.inconsistent_landmark_ids.iter().copied().collect(),
        )
    }
    /// The newest solve's landmarks: id, map rotation (identity for a point) and map position.
    pub fn landmarks(&self) -> &[(u64, Mat3, Vec3)] {
        &self.landmarks
    }
    /// The newest solve's map -> frame alignments (frame id, yaw about z, translation), one per observable world frame.
    pub fn world_alignment(&self) -> &[(u32, f64, Vec3)] {
        &self.world_alignment
    }
    /// World positions as priors on their nearest keyframes, the mount carried through the odometry between them; ones newer than every scan wait.
    pub(crate) fn position_priors(&self) -> Vec<PositionPrior> {
        self.world_positions
            .iter()
            .filter_map(|&(time, frame, lever, world, covariance)| {
                let gap = self.keyframe_gap(time)?;
                // keyframe -> pose at the fix -> sensor, in the keyframe's (level, planar_pose_graph) frame
                let mount = mat3::mat_vec(&gap.tilt, &mat3::mat_vec(&gap.rotation, &lever));
                let lever = mat3::add(&mount, &gap.translation);
                // the gap's odometry error estimate in the map frame: its shift moves the sensor, its turn swings the mount
                let swing = mat3::skew(&mount);
                let gap_covariance: Mat3 = std::array::from_fn(|row| {
                    std::array::from_fn(|col| {
                        (0..3)
                            .map(|axis| {
                                swing[row][axis] * gap.turn_variances[axis] * swing[col][axis]
                            })
                            .sum::<f64>()
                            + if row == col {
                                gap.shift_variances[row]
                            } else {
                                0.0
                            }
                    })
                });
                let to_map = self.key_poses.get(gap.keyframe).rotation_global;
                let gap_covariance = mat3::mat_mul(
                    &mat3::mat_mul(&to_map, &gap_covariance),
                    &mat3::transpose(&to_map),
                );
                Some(PositionPrior {
                    keyframe: gap.keyframe,
                    frame,
                    lever,
                    world,
                    covariance: mat3::add_mat(&covariance, &gap_covariance),
                })
            })
            .collect()
    }
    /// The keyframe nearest `time`: the first for a time before it, the newest for a time after it; None without keyframes.
    pub(crate) fn nearest_keyframe(&self, time: f64) -> Option<usize> {
        let keyframe_count = self.key_poses.len();
        let time_of = |keyframe: usize| self.key_poses.fixed(keyframe).time;
        if keyframe_count == 0 {
            return None;
        }
        if time < time_of(0) {
            return Some(0);
        }
        // the first keyframe at or after `time` (keyframe times rise), a binary search
        let (mut lo, mut hi) = (0, keyframe_count);
        while lo < hi {
            let mid = (lo + hi) / 2;
            if time_of(mid) < time {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        if lo == keyframe_count {
            return Some(keyframe_count - 1);
        }
        let after = lo.max(1);
        Some(
            if after == keyframe_count || time - time_of(after - 1) <= time_of(after) - time {
                after - 1
            } else {
                after
            },
        )
    }
    /// The newest scan's time, if any scan since the first keyframe.
    pub(crate) fn newest_odometry_time(&self) -> Option<f64> {
        self.scan_odometry.last()?.last().map(|scan| scan.0)
    }
    /// Whether a fix or sighting the newest solve left out (newer than every scan then) now has a scan at or after it.
    pub fn waiting_measurement_ready(&self) -> bool {
        let Some(newest) = self.newest_odometry_time() else {
            return false;
        };
        self.world_positions_waiting
            .iter()
            .any(|&index| self.world_positions[index].0 <= newest)
            || self
                .landmark_sightings_waiting
                .iter()
                .any(|&index| self.landmark_sightings[index].0 <= newest)
    }
    /// The fixes and sightings newer than the newest scan, which a solve now leaves out (`waiting_measurement_ready`).
    pub(crate) fn note_waiting_measurements(&mut self) {
        let newest = self.newest_odometry_time().unwrap_or(f64::NEG_INFINITY);
        self.world_positions_waiting = (0..self.world_positions.len())
            .filter(|&index| self.world_positions[index].0 > newest)
            .collect();
        self.landmark_sightings_waiting = (0..self.landmark_sightings.len())
            .filter(|&index| self.landmark_sightings[index].0 > newest)
            .collect();
    }
    /// The raw odometry pose (rotation, translation) at `time`, interpolated between the scans around it; None outside them.
    pub(crate) fn odometry_at(&self, time: f64) -> Option<(Mat3, Vec3)> {
        // the keyframe at or before `time`, its scans, and the next keyframe's scan; before the first, the scans before it
        let scans: Vec<_> = match self
            .scan_odometry
            .partition_point(|scans| scans[0].0 <= time)
            .checked_sub(1)
        {
            Some(segment) => {
                let next = self.scan_odometry.get(segment + 1).map(|scans| &scans[0]);
                self.scan_odometry[segment].iter().chain(next).collect()
            }
            None => {
                let first = self.scan_odometry.first().map(|scans| &scans[0]);
                self.scan_odometry_before_first
                    .iter()
                    .chain(first)
                    .collect()
            }
        };
        let after = scans.partition_point(|scan| scan.0 < time);
        let &&(after_time, after_rotation, after_translation) = scans.get(after)?;
        if after_time == time {
            return Some((after_rotation, after_translation));
        }
        // before every scan: no odometry to carry it
        let before = after.checked_sub(1)?;
        let &(before_time, before_rotation, before_translation) = scans[before];
        let share = (time - before_time) / (after_time - before_time);
        Some((
            mat3::slerp(&before_rotation, &after_rotation, share),
            std::array::from_fn(|axis| {
                before_translation[axis]
                    + share * (after_translation[axis] - before_translation[axis])
            }),
        ))
    }
    /// The raw odometry from `time`'s nearest keyframe to `time` (`KeyframeGap`); None outside the scans seen.
    pub(crate) fn keyframe_gap(&self, time: f64) -> Option<KeyframeGap> {
        let keyframe = self.nearest_keyframe(time)?;
        // every scan from the first keyframe on is in `scan_odometry`: only a time newer than the newest scan finds none
        let &(_, keyframe_rotation, keyframe_translation) =
            self.scan_odometry.get(keyframe)?.first()?;
        let (rotation_at, translation_at) = self.odometry_at(time)?;
        let back = mat3::transpose(&keyframe_rotation);
        let translation = mat3::mat_vec(&back, &mat3::sub(&translation_at, &keyframe_translation));
        // planar_pose_graph: the keyframe's level frame, as its pose is
        let tilt = self
            .keyframe_tilts
            .get(keyframe)
            .copied()
            .unwrap_or(mat3::identity());
        // its error estimate as an odometry edge's
        let [xy, z_variance, yaw, tilt_variance] = crate::solve::edges::motion_variances(
            &self.config,
            mat3::norm(&translation),
            mat3::angular_distance(&keyframe_rotation, &rotation_at),
        );
        Some(KeyframeGap {
            keyframe,
            rotation: mat3::mat_mul(&back, &rotation_at),
            translation: mat3::mat_vec(&tilt, &translation),
            tilt,
            turn_variances: [tilt_variance, tilt_variance, yaw],
            shift_variances: [xy, xy, z_variance],
        })
    }
    /// A body-frame sighting at `time` carried to its nearest keyframe through the odometry between them, plus that odometry's error estimate.
    pub(crate) fn sighting_from_keyframe(
        &self,
        time: f64,
        rotation: &Mat3,
        position: &Vec3,
        information: &[[f64; 6]; 6],
    ) -> Option<(usize, Mat3, Vec3, [[f64; 6]; 6])> {
        let gap = self.keyframe_gap(time)?;
        // keyframe -> sighting pose -> landmark, in the keyframe's raw body frame, then its level frame
        let (rotation, offset, information) =
            crate::solve::landmarks::leveled(&gap.rotation, rotation, position, information);
        let (rotation, offset, information) =
            crate::solve::landmarks::leveled(&gap.tilt, &rotation, &offset, &information);
        // the gap's odometry error estimate: its turn rotates the landmark and swings its offset, its shift moves it
        let (keyframe, gap_translation) = (gap.keyframe, gap.translation);
        let (turn_variances, shift_variances) = (gap.turn_variances, gap.shift_variances);
        let measured_back = mat3::transpose(&rotation);
        let swing = mat3::skew(&offset);
        let turn_jacobian: [[f64; 3]; 6] = std::array::from_fn(|row| {
            std::array::from_fn(|axis| {
                if row < 3 {
                    measured_back[row][axis]
                } else {
                    -swing[row - 3][axis]
                }
            })
        });
        let mut covariance = crate::solve::landmarks::known_inverse(&information);
        let known: [bool; 6] =
            std::array::from_fn(|component| covariance[component][component] > 0.0);
        for row in (0..6).filter(|&row| known[row]) {
            for col in (0..6).filter(|&col| known[col]) {
                covariance[row][col] += (0..3)
                    .map(|axis| {
                        turn_jacobian[row][axis] * turn_variances[axis] * turn_jacobian[col][axis]
                    })
                    .sum::<f64>();
            }
            if row >= 3 {
                covariance[row][row] += shift_variances[row - 3];
            }
        }
        Some((
            keyframe,
            rotation,
            mat3::add(&offset, &gap_translation),
            crate::solve::landmarks::known_inverse(&covariance),
        ))
    }
    /// Sightings from their nearest keyframes (`sighting_from_keyframe`), landmarks numbered densely, with ids.
    pub(crate) fn sightings(&self) -> (Vec<LandmarkSighting>, Vec<u64>) {
        let mut ids: Vec<u64> = Vec::new();
        let sightings = self
            .landmark_sightings
            .iter()
            .filter_map(
                |&(time, id, rotation, position, information, inlier_probability)| {
                    let (keyframe, rotation, position, information) =
                        self.sighting_from_keyframe(time, &rotation, &position, &information)?;
                    let landmark = ids
                        .iter()
                        .position(|&existing_id| existing_id == id)
                        .unwrap_or_else(|| {
                            ids.push(id);
                            ids.len() - 1
                        });
                    Some(LandmarkSighting {
                        keyframe,
                        landmark,
                        rotation,
                        position,
                        information,
                        // unset: the config's `landmark_inlier_probability`
                        inlier_probability: crate::solve::landmarks::inlier_probability_or(
                            inlier_probability,
                            self.config.landmark_inlier_probability,
                        ),
                    })
                },
            )
            .collect();
        (sightings, ids)
    }
    /// `sightings` without the moved landmarks, renumbered, and the known inliers (`inconsistent_landmarks`).
    pub(crate) fn consistent_sightings(&mut self) -> (Vec<LandmarkSighting>, Vec<u64>) {
        let (sightings, ids) = self.sightings();
        let (inconsistent, agreeing) = self.inconsistent_landmarks(&sightings);
        // group agreement outweighs one sighting's chi-square against the odometry error estimate, which can be wrong
        let sightings: Vec<LandmarkSighting> = sightings
            .into_iter()
            .map(|sighting| {
                if agreeing.contains(&sighting.landmark)
                    && !inconsistent.contains_key(&sighting.landmark)
                {
                    LandmarkSighting {
                        inlier_probability: 1.0,
                        ..sighting
                    }
                } else {
                    sighting
                }
            })
            .collect();
        for (&landmark, reason) in &inconsistent {
            let id = ids[landmark];
            if self.inconsistent_landmark_ids.insert(id) {
                eprintln!("gsc_pgo: landmark {id} left out: {reason}");
            }
        }
        if inconsistent.is_empty() {
            return (sightings, ids);
        }
        let mut kept_ids: Vec<u64> = Vec::new();
        let sightings = sightings
            .into_iter()
            .filter(|sighting| !inconsistent.contains_key(&sighting.landmark))
            .map(|sighting| {
                let id = ids[sighting.landmark];
                let landmark = kept_ids
                    .iter()
                    .position(|&existing_id| existing_id == id)
                    .unwrap_or_else(|| {
                        kept_ids.push(id);
                        kept_ids.len() - 1
                    });
                LandmarkSighting {
                    landmark,
                    ..sighting
                }
            })
            .collect();
        (sightings, kept_ids)
    }
    /// Moved landmarks (and why) and agreeing ones; Bonferroni chi-square cutoffs drop a still one with chance <= 1 - p.
    pub(crate) fn inconsistent_landmarks(
        &self,
        sightings: &[LandmarkSighting],
    ) -> (
        std::collections::BTreeMap<usize, String>,
        std::collections::BTreeSet<usize>,
    ) {
        let default_probability = self.config.landmark_inlier_probability;
        // each sighting where it puts its landmark on the current map, that position's covariance, its inlier probability
        let mut placed: Vec<PlacedLandmark> = sightings
            .iter()
            .filter_map(|sighting| {
                let full = crate::solve::landmarks::known_inverse(&sighting.information);
                let covariance: Mat3 =
                    std::array::from_fn(|row| std::array::from_fn(|col| full[3 + row][3 + col]));
                if (0..3).any(|axis| covariance[axis][axis] <= 0.0) {
                    return None;
                }
                let rotation = self.key_poses.get(sighting.keyframe).rotation_global;
                Some(PlacedLandmark {
                    landmark: sighting.landmark,
                    keyframe: sighting.keyframe,
                    world: mat3::add(
                        &self.key_poses.position(sighting.keyframe),
                        &mat3::mat_vec(&rotation, &sighting.position),
                    ),
                    covariance: mat3::mat_mul(
                        &mat3::mat_mul(&rotation, &covariance),
                        &mat3::transpose(&rotation),
                    ),
                    inlier_probability: crate::solve::landmarks::inlier_probability_or(
                        sighting.inlier_probability,
                        default_probability,
                    ),
                })
            })
            .collect();
        placed.sort_by_key(|placed_landmark| placed_landmark.keyframe);
        // a visit: sightings each within the target submap's half range of keyframes of the one before (as `landmark_proposal`)
        let half_range = self.config.target_half_range(1);
        let mut visits: Vec<&[PlacedLandmark]> = Vec::new();
        let mut start = 0;
        for index in 1..=placed.len() {
            if index == placed.len()
                || placed[index].keyframe > placed[index - 1].keyframe + half_range
            {
                visits.push(&placed[start..index]);
                start = index;
            }
        }
        let mut inconsistent = std::collections::BTreeMap::new();
        self.judge_within_visits(&visits, &mut inconsistent);
        let agreeing = judge_across_visits(&visits, &mut inconsistent);
        (inconsistent, agreeing)
    }
    /// Within each visit, any two sightings of one landmark apart beyond their covariances and the odometry between them.
    fn judge_within_visits(
        &self,
        visits: &[&[PlacedLandmark]],
        inconsistent: &mut std::collections::BTreeMap<usize, String>,
    ) {
        let mut sums = None;
        for visit in visits {
            let mut by_landmark: std::collections::BTreeMap<usize, Vec<&PlacedLandmark>> =
                Default::default();
            for seen in visit.iter() {
                by_landmark.entry(seen.landmark).or_default().push(seen);
            }
            for (landmark, seen) in by_landmark {
                let pairs = (seen.len() * seen.len().saturating_sub(1) / 2) as f64;
                if pairs == 0.0 {
                    continue;
                }
                let sums = sums.get_or_insert_with(|| {
                    crate::loop_overlap::odometry_error_estimate_sums(
                        &self.key_poses,
                        &self.config,
                        None,
                    )
                });
                for (first_index, second_index) in (0..seen.len()).flat_map(|first_index| {
                    (first_index + 1..seen.len())
                        .map(move |second_index| (first_index, second_index))
                }) {
                    let (first, second) = (seen[first_index], seen[second_index]);
                    let probability = first.inlier_probability.min(second.inlier_probability);
                    let cutoff = crate::solve::landmarks::inlier_cutoff(
                        1.0 - (1.0 - probability) / pairs,
                        3,
                    );
                    let drift = crate::loop_overlap::odometry_covariance(
                        sums,
                        first.keyframe,
                        second.keyframe,
                        &second.world,
                    );
                    let covariance = mat3::add_mat(
                        &mat3::add_mat(&first.covariance, &second.covariance),
                        &drift,
                    );
                    let squared =
                        squared_mahalanobis(&mat3::sub(&second.world, &first.world), &covariance);
                    if squared > cutoff {
                        inconsistent.entry(landmark).or_insert_with(|| {
                            format!(
                                "its sightings from keyframes {} and {} in one visit disagree (squared Mahalanobis {squared:.1} > {cutoff:.1})",
                                first.keyframe, second.keyframe
                            )
                        });
                    }
                }
            }
        }
    }
}

/// A sighting placed on the current map for the consistency check: landmark, keyframe, map position, covariance, inlier probability.
pub(crate) struct PlacedLandmark {
    landmark: usize,
    keyframe: usize,
    world: Vec3,
    covariance: Mat3,
    inlier_probability: f64,
}

/// `offset^T covariance^-1 offset`; infinite for a singular `covariance`.
fn squared_mahalanobis(offset: &Vec3, covariance: &Mat3) -> f64 {
    match mat3::inverse(covariance) {
        Some(back) => {
            let scaled = mat3::mat_vec(&back, offset);
            (0..3).map(|axis| offset[axis] * scaled[axis]).sum()
        }
        None => f64::INFINITY,
    }
}

/// The odometry drift between two visits as a turn about z then a shift, fitted to landmark positions (`before`, `after`).
fn common_drift(before: &[Vec3], after: &[Vec3]) -> (Mat3, Vec3) {
    let count = before.len() as f64;
    let mean = |points: &[Vec3]| -> Vec3 {
        std::array::from_fn(|axis| points.iter().map(|point| point[axis]).sum::<f64>() / count)
    };
    let (centre_before, centre_after) = (mean(before), mean(after));
    // the turn: 2D Procrustes on the centred xy (none from a single landmark)
    let (mut cross, mut dot) = (0.0, 0.0);
    for (before_point, after_point) in before.iter().zip(after) {
        let (bx, by) = (
            before_point[0] - centre_before[0],
            before_point[1] - centre_before[1],
        );
        let (ax, ay) = (
            after_point[0] - centre_after[0],
            after_point[1] - centre_after[1],
        );
        cross += bx * ay - by * ax;
        dot += bx * ax + by * ay;
    }
    let turn = mat3::rot_z(cross.atan2(dot));
    let shift = mat3::sub(&centre_after, &mat3::mat_vec(&turn, &centre_before));
    (turn, shift)
}

/// Across two visits, drop landmarks off the others' fitted drift (leave-one-out, worst first); returns those agreeing.
fn judge_across_visits(
    visits: &[&[PlacedLandmark]],
    inconsistent: &mut std::collections::BTreeMap<usize, String>,
) -> std::collections::BTreeSet<usize> {
    let mut agreeing = std::collections::BTreeSet::new();
    // per visit and landmark: its mean position, mean covariance, lowest inlier probability, and first keyframe
    let summaries: Vec<std::collections::BTreeMap<usize, (Vec3, Mat3, f64, usize)>> = visits
        .iter()
        .map(|visit| {
            let mut by_landmark: std::collections::BTreeMap<usize, Vec<&PlacedLandmark>> =
                Default::default();
            for seen in visit.iter() {
                by_landmark.entry(seen.landmark).or_default().push(seen);
            }
            by_landmark
                .into_iter()
                .map(|(landmark, seen)| {
                    let count = seen.len() as f64;
                    let world = std::array::from_fn(|axis| {
                        seen.iter()
                            .map(|sighting| sighting.world[axis])
                            .sum::<f64>()
                            / count
                    });
                    let covariance = std::array::from_fn(|row| {
                        std::array::from_fn(|col| {
                            seen.iter()
                                .map(|sighting| sighting.covariance[row][col])
                                .sum::<f64>()
                                / count
                        })
                    });
                    let probability = seen
                        .iter()
                        .map(|sighting| sighting.inlier_probability)
                        .fold(1.0, f64::min);
                    (landmark, (world, covariance, probability, seen[0].keyframe))
                })
                .collect()
        })
        .collect();
    for (visit_index, before) in summaries.iter().enumerate() {
        for after in &summaries[visit_index + 1..] {
            let mut common: Vec<usize> = before
                .keys()
                .filter(|landmark| after.contains_key(landmark))
                .copied()
                .collect();
            let tests = common.len() as f64;
            while common.len() >= 3 {
                // each landmark against the drift fitted to the others
                let worst = common
                    .iter()
                    .map(|&landmark| {
                        let others: Vec<usize> = common
                            .iter()
                            .copied()
                            .filter(|&other_landmark| other_landmark != landmark)
                            .collect();
                        let positions = |side: &std::collections::BTreeMap<
                            usize,
                            (Vec3, Mat3, f64, usize),
                        >|
                         -> Vec<Vec3> {
                            others
                                .iter()
                                .map(|other_landmark| side[other_landmark].0)
                                .collect()
                        };
                        let (turn, shift) = common_drift(&positions(before), &positions(after));
                        let (from, to) = (&before[&landmark], &after[&landmark]);
                        let predicted = mat3::add(&mat3::mat_vec(&turn, &from.0), &shift);
                        // its own two covariances, plus the fit's: the others' mean pair covariance over their count
                        let fit: Mat3 = std::array::from_fn(|row| {
                            std::array::from_fn(|col| {
                                others
                                    .iter()
                                    .map(|other_landmark| {
                                        before[other_landmark].1[row][col]
                                            + after[other_landmark].1[row][col]
                                    })
                                    .sum::<f64>()
                                    / (others.len() * others.len()) as f64
                            })
                        });
                        let turned =
                            mat3::mat_mul(&mat3::mat_mul(&turn, &from.1), &mat3::transpose(&turn));
                        let covariance = mat3::add_mat(&mat3::add_mat(&turned, &to.1), &fit);
                        let off = mat3::sub(&to.0, &predicted);
                        let squared = squared_mahalanobis(&off, &covariance);
                        let probability = from.2.min(to.2);
                        let cutoff = crate::solve::landmarks::inlier_cutoff(
                            1.0 - (1.0 - probability) / tests,
                            3,
                        );
                        (landmark, squared, cutoff, mat3::norm(&off), from.3, to.3)
                    })
                    .max_by(|candidate, other_candidate| {
                        (candidate.1 / candidate.2)
                            .total_cmp(&(other_candidate.1 / other_candidate.2))
                    })
                    .expect("three or more");
                let (landmark, squared, cutoff, apart, first, second) = worst;
                if squared <= cutoff {
                    agreeing.extend(common.iter().copied());
                    break;
                }
                inconsistent.entry(landmark).or_insert_with(|| {
                    format!(
                        "it moved between its visits at keyframes {first} and {second}: {apart:.2} m off the drift the other {} \
                         landmarks seen in both share (squared Mahalanobis {squared:.1} > {cutoff:.1})",
                        common.len() - 1
                    )
                });
                common.retain(|&remaining_landmark| remaining_landmark != landmark);
            }
        }
    }
    agreeing
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use crate::gsc_pgo::{CloudWithPose, Config, GscPgo, Mode, PoseWithTime};
    use crate::mat3;
    use crate::solve::landmarks::LandmarkSighting;

    /// A robot driving at 1 m/s while turning sees a tag between two keyframes: the solved tag is where it is, not where its nearest keyframe would see it.
    #[test]
    fn a_sighting_between_keyframes_moves_through_the_odometry() {
        let mut pgo = GscPgo::new(Config {
            mode: Mode::Deterministic,
            odometry_error_estimate_from_lidar_range: false,
            auto_aggregate_cloud_size: 0,
            drop_reseen_points: false,
            ..Config::default()
        });
        pgo.set_wait_for_due_jobs(true);
        let (speed, turn_rate, scan_period) = (1.0, 0.1, 0.1);
        let pose_at = |time: f64| (mat3::rot_z(turn_rate * time), [speed * time, 0.0, 0.0]);
        for scan in 0..200 {
            let time = scan as f64 * scan_period;
            let (rotation, translation) = pose_at(time);
            let mut pose = PoseWithTime::new(rotation, translation);
            pose.set_time(scan / 10, (scan % 10) as u32 * 100_000_000);
            if pgo.add_key_pose(&CloudWithPose {
                cloud: None::<Arc<Vec<[f32; 3]>>>,
                pose,
            }) {
                pgo.update();
            }
        }
        // halfway between two keyframes, and between two scans
        let keyframe_times: Vec<f64> = pgo
            .key_poses()
            .iter()
            .map(|keyframe| keyframe.time)
            .collect();
        assert!(keyframe_times.len() > 4, "{keyframe_times:?}");
        let seen_at = (keyframe_times[2] + keyframe_times[3]) / 2.0 + 0.03;
        let tag = [6.0, 2.0, 0.5];
        let (rotation, translation) = pose_at(seen_at);
        let body = mat3::mat_vec(&mat3::transpose(&rotation), &mat3::sub(&tag, &translation));
        let tag_variance = 0.0025;
        let covariance = [
            [tag_variance, 0.0, 0.0],
            [0.0, tag_variance, 0.0],
            [0.0, 0.0, tag_variance],
        ];
        let sighting = LandmarkSighting::point(0, 0, body, covariance);
        pgo.add_landmark_factor(
            seen_at,
            7,
            sighting.rotation,
            sighting.position,
            sighting.information,
            f64::NAN,
        );
        pgo.finish();
        let (sightings, _) = pgo.sightings();
        let keyframe = sightings[0].keyframe;
        let &(_, _, solved) = pgo.landmarks().first().expect("landmark solved");
        let error = mat3::norm(&mat3::sub(&solved, &tag));
        // the old way: the body-frame sighting as if seen from the keyframe
        let as_if_from_keyframe = mat3::add(
            &pgo.key_poses().position(keyframe),
            &mat3::mat_vec(&pgo.key_poses().get(keyframe).rotation_global, &body),
        );
        let old_error = mat3::norm(&mat3::sub(&as_if_from_keyframe, &tag));
        assert!(
            error < tag_variance.sqrt(),
            "solved {solved:?}, truth {tag:?}"
        );
        assert!(
            old_error > 4.0 * error && old_error > tag_variance.sqrt(),
            "old {old_error}, new {error}"
        );
    }

    /// A world fix between two keyframes, its antenna off the body: the prior puts the keyframe where the fix says, the old lever would not.
    #[test]
    fn a_world_fix_between_keyframes_moves_through_the_odometry() {
        let mut pgo = GscPgo::new(Config {
            mode: Mode::Deterministic,
            odometry_error_estimate_from_lidar_range: false,
            auto_aggregate_cloud_size: 0,
            drop_reseen_points: false,
            ..Config::default()
        });
        pgo.set_wait_for_due_jobs(true);
        let (speed, turn_rate) = (1.0, 0.1);
        let pose_at = |time: f64| (mat3::rot_z(turn_rate * time), [speed * time, 0.0, 0.0]);
        for scan in 0..100 {
            let (rotation, translation) = pose_at(scan as f64 / 10.0);
            let mut pose = PoseWithTime::new(rotation, translation);
            pose.set_time(scan / 10, (scan % 10) as u32 * 100_000_000);
            pgo.add_key_pose(&CloudWithPose {
                cloud: None::<Arc<Vec<[f32; 3]>>>,
                pose,
            });
        }
        let keyframe_times: Vec<f64> = pgo
            .key_poses()
            .iter()
            .map(|keyframe| keyframe.time)
            .collect();
        let fixed_at = (keyframe_times[2] + keyframe_times[3]) / 2.0 + 0.03;
        let antenna = [-0.3, 0.2, 0.4];
        let (rotation, translation) = pose_at(fixed_at);
        let world = mat3::add(&translation, &mat3::mat_vec(&rotation, &antenna));
        let fix_variance = 0.0025;
        let covariance = [
            [fix_variance, 0.0, 0.0],
            [0.0, fix_variance, 0.0],
            [0.0, 0.0, fix_variance],
        ];
        pgo.add_coordinate_factor(fixed_at, 0, antenna, world, covariance);
        let priors = pgo.position_priors();
        let prior = &priors[0];
        let keyframe = pgo.key_poses().get(prior.keyframe);
        let placed = |lever: &mat3::Vec3| {
            mat3::add(
                &keyframe.translation_global,
                &mat3::mat_vec(&keyframe.rotation_global, lever),
            )
        };
        let error = mat3::norm(&mat3::sub(&placed(&prior.lever), &world));
        let old_error = mat3::norm(&mat3::sub(&placed(&antenna), &world));
        assert!(error < 1e-9, "prior places the antenna {error} m off");
        assert!(old_error > fix_variance.sqrt(), "old {old_error}");
        // only the gap's odometry error estimate on top of the fix's own
        assert!((0..3).all(|axis| prior.covariance[axis][axis] >= fix_variance));
        assert!((0..3).all(|axis| prior.covariance[axis][axis] < fix_variance * 1.5));
    }

    /// The robot stops after its newest keyframe and sees a tag: a solve places it from that keyframe at once, and a later keyframe keeps it there.
    #[test]
    fn a_sighting_after_the_newest_keyframe_is_solved() {
        let mut pgo = GscPgo::new(Config {
            mode: Mode::Deterministic,
            odometry_error_estimate_from_lidar_range: false,
            auto_aggregate_cloud_size: 0,
            drop_reseen_points: false,
            ..Config::default()
        });
        pgo.set_wait_for_due_jobs(true);
        // 1 m/s for 5 s, then standing still at x = 5.0 (between keyframe distances)
        let position_at = |time: f64| [time.min(5.0), 0.0, 0.0];
        let add_scan = |pgo: &mut GscPgo, scan: i32| {
            let mut pose = PoseWithTime::new(mat3::identity(), position_at(scan as f64 / 10.0));
            pose.set_time(scan / 10, (scan % 10) as u32 * 100_000_000);
            pgo.add_key_pose(&CloudWithPose {
                cloud: None::<Arc<Vec<[f32; 3]>>>,
                pose,
            });
            // as the module: a solve step on a keyframe or when a waiting fix or sighting became placeable
            pgo.update();
        };
        for scan in 0..60 {
            add_scan(&mut pgo, scan);
        }
        let newest_keyframe_time = pgo.key_poses().last().expect("keyframes").time;
        let seen_at = 6.5;
        assert!(seen_at > newest_keyframe_time + 1.0);
        let tag = [7.0, 1.0, 0.3];
        let body = mat3::sub(&tag, &position_at(seen_at));
        let tag_variance = 0.0025;
        let covariance = [
            [tag_variance, 0.0, 0.0],
            [0.0, tag_variance, 0.0],
            [0.0, 0.0, tag_variance],
        ];
        let sighting = LandmarkSighting::point(0, 0, body, covariance);
        // seen before the scan at its time arrived: it waits, then the scans standing still bring it in
        pgo.add_landmark_factor(
            seen_at,
            7,
            sighting.rotation,
            sighting.position,
            sighting.information,
            f64::NAN,
        );
        // standing still: the scan at its time places it on the newest keyframe, no new keyframe needed
        for scan in 60..90 {
            add_scan(&mut pgo, scan);
        }
        let keyframes = pgo.key_poses().len();
        assert_eq!(pgo.key_poses().last().unwrap().time, newest_keyframe_time);
        let (sightings, _) = pgo.sightings();
        assert_eq!(sightings.len(), 1);
        assert_eq!(sightings[0].keyframe, keyframes - 1);
        // a deterministic solve lands on advancing scans, which standing still has none of: settle it here
        pgo.finish();
        assert_eq!(pgo.key_poses().len(), keyframes);
        let &(_, _, solved) = pgo
            .landmarks()
            .first()
            .expect("landmark solved without a new keyframe");
        assert!(
            mat3::norm(&mat3::sub(&solved, &tag)) < tag_variance.sqrt(),
            "{solved:?}"
        );
        let scan = 90;
        // driving on: the sighting may move to a nearer keyframe, through the same odometry, so the tag stays put
        let moves_at = scan as f64 / 10.0;
        let later = |pgo: &mut GscPgo, scan: i32| {
            let time = scan as f64 / 10.0;
            let mut pose = PoseWithTime::new(mat3::identity(), [5.0 + (time - moves_at), 0.0, 0.0]);
            pose.set_time(scan / 10, (scan % 10) as u32 * 100_000_000);
            pgo.add_key_pose(&CloudWithPose {
                cloud: None::<Arc<Vec<[f32; 3]>>>,
                pose,
            });
            pgo.update();
        };
        for scan in scan..scan + 40 {
            later(&mut pgo, scan);
        }
        pgo.finish();
        let &(_, _, solved) = pgo.landmarks().first().expect("landmark solved");
        assert!(
            mat3::norm(&mat3::sub(&solved, &tag)) < tag_variance.sqrt(),
            "{solved:?}"
        );
    }

    /// A tag at `tag` (world) seen at `time` with position sd `sd` (m) and inlier probability `inlier_probability` (NaN = unset).
    struct TagSeen {
        time: f64,
        id: u64,
        tag: mat3::Vec3,
        sd: f64,
        inlier_probability: f64,
    }

    /// Drive `truth` (time -> pose) for `duration` s at 10 Hz, the odometry off by `drift` and stated at `xy_per_sqrt_m`, seeing `tags`; then finish.
    fn drive(
        truth: impl Fn(f64) -> (mat3::Mat3, mat3::Vec3),
        drift: impl Fn(f64) -> mat3::Vec3,
        xy_per_sqrt_m: f64,
        duration: f64,
        tags: &[TagSeen],
    ) -> GscPgo {
        let mut config = Config {
            mode: Mode::Deterministic,
            odometry_error_estimate_from_lidar_range: false,
            auto_aggregate_cloud_size: 0,
            drop_reseen_points: false,
            graph_simplify: false,
            ..Config::default()
        };
        config
            .robot_calibration
            .odometry_error_estimate
            .xy_per_sqrt_m = xy_per_sqrt_m;
        let mut pgo = GscPgo::new(config);
        pgo.set_wait_for_due_jobs(true);
        let mut next_tag = 0;
        for scan in 0..=(duration * 10.0).round() as i32 {
            let time = scan as f64 / 10.0;
            while next_tag < tags.len() && tags[next_tag].time <= time {
                let seen = &tags[next_tag];
                let (rotation, position) = truth(seen.time);
                let body = mat3::mat_vec(
                    &mat3::transpose(&rotation),
                    &mat3::sub(&seen.tag, &position),
                );
                let variance = seen.sd * seen.sd;
                let covariance = [
                    [variance, 0.0, 0.0],
                    [0.0, variance, 0.0],
                    [0.0, 0.0, variance],
                ];
                let point = LandmarkSighting::point(0, 0, body, covariance);
                pgo.add_landmark_factor(
                    seen.time,
                    seen.id,
                    point.rotation,
                    point.position,
                    point.information,
                    seen.inlier_probability,
                );
                next_tag += 1;
            }
            let (rotation, position) = truth(time);
            let mut pose = PoseWithTime::new(rotation, mat3::add(&position, &drift(time)));
            pose.set_time(scan / 10, (scan % 10) as u32 * 100_000_000);
            if pgo.add_key_pose(&CloudWithPose {
                cloud: None::<Arc<Vec<[f32; 3]>>>,
                pose,
            }) {
                pgo.update();
            }
        }
        pgo.finish();
        pgo
    }

    /// Seven tags on a board, seen leaving and coming back; one was moved 3 m in between: it alone is left out and the six pull the drift back.
    #[test]
    fn a_moved_tag_is_left_out_and_the_rest_close_the_loop() {
        // 10 m out along x, turn, 10 m back; the odometry drifts 0.3 m sideways by the end
        let truth = |time: f64| {
            if time < 10.0 {
                (mat3::identity(), [time, 0.0, 0.0])
            } else {
                (mat3::rot_z(std::f64::consts::PI), [20.0 - time, 0.0, 0.0])
            }
        };
        let drift = |time: f64| [0.0, 0.3 * time / 20.0, 0.0];
        let (moved, shift) = (4, [0.0, 3.0, 0.0]);
        let board = |id: u64| [-2.0, id as f64 * 0.5 - 1.5, 0.5];
        let mut tags = Vec::new();
        for (visit, time) in [0.2, 19.9].into_iter().enumerate() {
            for id in 0..7 {
                let mut tag = board(id);
                if id == moved && visit == 1 {
                    tag = mat3::add(&tag, &shift);
                }
                tags.push(TagSeen {
                    time: time + id as f64 * 0.01,
                    id,
                    tag,
                    sd: 0.05,
                    inlier_probability: f64::NAN,
                });
            }
        }
        // an odometry error estimate that admits that drift (sd 0.22 m over the 20 m)
        let pgo = drive(truth, drift, 0.05, 20.0, &tags);
        assert_eq!(
            pgo.inconsistent_landmark_ids
                .iter()
                .copied()
                .collect::<Vec<_>>(),
            vec![moved]
        );
        let solved: Vec<u64> = pgo.landmarks().iter().map(|landmark| landmark.0).collect();
        assert_eq!(solved, vec![0, 1, 2, 3, 5, 6]);
        let last = pgo.key_poses().last().unwrap();
        let error = mat3::norm(&mat3::sub(&last.translation_global, &truth(last.time).1));
        assert!(
            error < 0.1,
            "newest keyframe {error} m off, the odometry 0.3 m"
        );
    }

    /// An 80 m loop whose odometry drifts 80 m: a 2 m-sd tag marked a known inlier (p = 1) is kept and closes it; unmarked, GNC rejects it.
    #[test]
    fn a_known_inlier_tag_closes_a_badly_drifted_loop() {
        // a 20 m square at 1 m/s
        let truth = |time: f64| {
            let side = ((time / 20.0).floor() as usize).min(3);
            let along = time - 20.0 * side as f64;
            let corners = [[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [0.0, 20.0]];
            let heading = side as f64 * std::f64::consts::FRAC_PI_2;
            let (cos_heading, sin_heading) = (heading.cos(), heading.sin());
            let [corner_x, corner_y] = corners[side];
            (
                mat3::rot_z(heading),
                [
                    corner_x + cos_heading * along,
                    corner_y + sin_heading * along,
                    0.0,
                ],
            )
        };
        let drift = |time: f64| [time, 0.0, 0.0];
        // stated odometry sd 9 m over the loop: 80 m is far past the default cutoff, so GNC drops an unmarked tag
        let end_error = |probability: f64| {
            let tags = [0.3, 79.9].map(|time| TagSeen {
                time,
                id: 9,
                tag: [-3.0, 1.0, 0.5],
                sd: 2.0,
                inlier_probability: probability,
            });
            let pgo = drive(truth, drift, 1.0, 80.0, &tags);
            let last = pgo.key_poses().last().unwrap();
            mat3::norm(&mat3::sub(&last.translation_global, &truth(last.time).1))
        };
        let (known, unmarked) = (end_error(1.0), end_error(f64::NAN));
        // the two 2 m sightings (relative variance 8 m²) against the odometry's 80 m² leave 80 x 8 / 88 = 7.3 m of the 80
        assert!(known < 10.0, "known inlier: newest keyframe {known} m off");
        assert!(
            unmarked > 70.0,
            "unmarked: newest keyframe {unmarked} m off"
        );
    }

    /// Seven still tags seen at both ends of an 80 m loop whose odometry drifts 80 m: none is taken for moved, and they close the loop.
    #[test]
    fn seven_still_tags_across_a_badly_drifted_loop_are_kept_and_close_it() {
        let truth = |time: f64| {
            let side = ((time / 20.0).floor() as usize).min(3);
            let along = time - 20.0 * side as f64;
            let corners = [[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [0.0, 20.0]];
            let heading = side as f64 * std::f64::consts::FRAC_PI_2;
            let (cos_heading, sin_heading) = (heading.cos(), heading.sin());
            let [corner_x, corner_y] = corners[side];
            (
                mat3::rot_z(heading),
                [
                    corner_x + cos_heading * along,
                    corner_y + sin_heading * along,
                    0.0,
                ],
            )
        };
        // the drift turns the end too, so the board's tags shift and rotate together
        let drift = |time: f64| [time, 0.1 * time, 0.0];
        let board = |id: u64| [-2.0, id as f64 * 0.5 - 1.5, 0.5];
        let tags: Vec<TagSeen> = [0.2, 79.8]
            .into_iter()
            .flat_map(|time| {
                (0..7).map(move |id| TagSeen {
                    time: time + id as f64 * 0.01,
                    id,
                    tag: board(id),
                    sd: 0.05,
                    inlier_probability: 0.999,
                })
            })
            .collect();
        let pgo = drive(truth, drift, 2.5, 80.0, &tags);
        assert!(pgo.inconsistent_landmark_ids.is_empty());
        assert_eq!(pgo.landmarks().len(), 7);
        let last = pgo.key_poses().last().unwrap();
        let error = mat3::norm(&mat3::sub(&last.translation_global, &truth(last.time).1));
        assert!(
            error < 0.5,
            "newest keyframe {error} m off, the odometry 80 m"
        );
    }

    /// Scans before the first keyframe carry odometry for a time before it; before every scan there is none.
    #[test]
    fn odometry_before_the_first_keyframe_comes_from_the_scans_before_it() {
        let mut pgo = GscPgo::new(Config::default());
        pgo.scan_odometry_before_first = vec![
            (1.0, mat3::identity(), [0.0, 0.0, 0.0]),
            (2.0, mat3::identity(), [1.0, 0.0, 0.0]),
        ];
        pgo.scan_odometry = vec![vec![(3.0, mat3::identity(), [3.0, 0.0, 0.0])]];
        assert_eq!(
            pgo.odometry_at(1.5).map(|odometry| odometry.1),
            Some([0.5, 0.0, 0.0])
        );
        assert_eq!(
            pgo.odometry_at(2.5).map(|odometry| odometry.1),
            Some([2.0, 0.0, 0.0])
        );
        assert!(pgo.odometry_at(0.5).is_none());
    }

    /// Eleven tags at both ends of an 80 m loop whose odometry drifts 77 m past its stated error: they agree on one drift, so at the default inlier probability they are all kept and close it.
    #[test]
    fn eleven_agreeing_tags_close_a_loop_the_odometry_estimate_cannot_explain() {
        let truth = |time: f64| {
            let side = ((time / 20.0).floor() as usize).min(3);
            let along = time - 20.0 * side as f64;
            let corners = [[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [0.0, 20.0]];
            let heading = side as f64 * std::f64::consts::FRAC_PI_2;
            let (cos_heading, sin_heading) = (heading.cos(), heading.sin());
            let [corner_x, corner_y] = corners[side];
            (
                mat3::rot_z(heading),
                [
                    corner_x + cos_heading * along,
                    corner_y + sin_heading * along,
                    0.0,
                ],
            )
        };
        let drift = |time: f64| [0.96 * time, 0.0, 0.0];
        let board = |id: u64| [-2.0, id as f64 * 0.3 - 1.5, 0.5];
        let tags: Vec<TagSeen> = [0.2, 79.6]
            .into_iter()
            .flat_map(|time| {
                (0..11).map(move |id| TagSeen {
                    time: time + id as f64 * 0.01,
                    id,
                    tag: board(id),
                    sd: 0.05,
                    inlier_probability: f64::NAN,
                })
            })
            .collect();
        // stated odometry sd 0.9 m over the loop: 77 m is 85 sd
        let pgo = drive(truth, drift, 0.1, 80.0, &tags);
        assert!(pgo.inconsistent_landmark_ids.is_empty());
        let ((solved, kept), _) = pgo.sighting_report();
        assert_eq!((solved, kept), (22, 22));
        let last = pgo.key_poses().last().unwrap();
        let error = mat3::norm(&mat3::sub(&last.translation_global, &truth(last.time).1));
        // the odometry's wrong stiffness spreads the 77 m unevenly over the loop, so the end keeps about 1% of it
        assert!(
            error < 1.0,
            "newest keyframe {error} m off, the odometry 77 m"
        );
    }

    /// Republishing sighting 3 replaces its factor: one sighting of the landmark in the solve, at the newer position.
    #[test]
    fn a_republished_sighting_replaces_its_factor() {
        let mut pgo = GscPgo::new(Config {
            mode: Mode::Deterministic,
            odometry_error_estimate_from_lidar_range: false,
            // keyframes without clouds
            auto_aggregate_cloud_size: 0,
            drop_reseen_points: false,
            ..Config::default()
        });
        pgo.set_wait_for_due_jobs(true);
        for scan in 0..20 {
            let mut pose = PoseWithTime::new(mat3::identity(), [scan as f64, 0.0, 0.0]);
            pose.set_time(scan, 0);
            pgo.add_key_pose(&CloudWithPose {
                cloud: None::<Arc<Vec<[f32; 3]>>>,
                pose,
            });
            pgo.update();
        }
        let covariance = [[0.0025, 0.0, 0.0], [0.0, 0.0025, 0.0], [0.0, 0.0, 0.0025]];
        let (older, newer) = (
            LandmarkSighting::point(0, 0, [1.0, 0.0, 0.0], covariance),
            LandmarkSighting::point(0, 0, [1.0, 2.0, 0.0], covariance),
        );
        pgo.replace_landmark_factor(
            3,
            (
                10.0,
                7,
                older.rotation,
                older.position,
                older.information,
                f64::NAN,
            ),
        );
        pgo.finish();
        assert!(!pgo.unsolved());
        pgo.replace_landmark_factor(
            3,
            (
                10.0,
                7,
                newer.rotation,
                newer.position,
                newer.information,
                f64::NAN,
            ),
        );
        assert!(pgo.unsolved(), "a replacement needs a solve");
        pgo.finish();
        let (sightings, ids) = pgo.sightings();
        assert_eq!((sightings.len(), ids), (1, vec![7]));
        assert_eq!(sightings[0].position, newer.position);
        let &(landmark, _, at) = pgo.landmarks().first().expect("landmark solved");
        assert_eq!(landmark, 7);
        let world = mat3::add(
            &pgo.key_poses().position(sightings[0].keyframe),
            &newer.position,
        );
        assert!(
            mat3::norm(&mat3::sub(&at, &world)) < 1e-6,
            "landmark at {at:?}, newer sighting puts it at {world:?}"
        );
    }
}

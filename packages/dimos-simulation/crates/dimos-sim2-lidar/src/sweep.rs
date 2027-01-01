// Copyright 2026-2027 Dimensional Inc.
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

//! One lidar's sweeps (once a port of the retired Python LidarSweep): pose history, when a sweep is due, and casting it with response.rs's falloff model always applied (its inert parameterization is "no falloff").

use std::collections::{BTreeMap, VecDeque};

use dimos_module::lcm_msgs::sensor_msgs::PointCloud2;
use dimos_module::lcm_msgs::world_msgs::WorldState;
use dimos_sim2_world::{body_names, body_rows, measured_ns};
use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use sim2_ray_scene::scene::Poses;

use crate::constants::{NS_PER_SECOND, POSE_HISTORY_SWEEPS, SEED_MIXER};
use crate::pattern::ScanPattern;
use crate::pointcloud;
use crate::response::ResponseModel;
use crate::sampling::Acquisition;
use crate::scene_cache::{self, LoadedScene};

type Vec3 = [f64; 3];
type Mat3 = [f64; 9];

fn rotate(mat: &Mat3, v: &Vec3) -> Vec3 {
    [
        mat[0] * v[0] + mat[1] * v[1] + mat[2] * v[2],
        mat[3] * v[0] + mat[4] * v[1] + mat[5] * v[2],
        mat[6] * v[0] + mat[7] * v[1] + mat[8] * v[2],
    ]
}

/// Every named body's current world position and rotation, for posing the scene and the sensor itself.
fn poses_by_path(state: &WorldState) -> Result<BTreeMap<String, (Vec3, Mat3)>, String> {
    let names = body_names(state)?;
    let rows = body_rows(state);
    Ok(names
        .into_iter()
        .zip(rows)
        .map(|(name, row)| {
            let pos = [row[0], row[1], row[2]];
            let mat = scene_cache::quat_to_mat3(row[3], row[4], row[5], row[6]);
            (name, (pos, mat))
        })
        .collect())
}

pub struct LidarSweepConfig {
    pub frame_id: String,
    pub world_frame_id: String,
    pub scan_hz: f64,
    pub motion_hz: f64,
    pub min_range: f64,
    pub max_range: f64,
    pub seed: i64,
    pub max_pose_gap_ns: i64,
    pub publish_truth: bool,
    /// Detection range by target reflectivity, grazing dropout and range noise; min_range doubles as its blind_range.
    pub response: ResponseModel,
}

/// One lidar's sweeps: its pose history, when a sweep is due, and the sweep cast from that history.
pub struct LidarSweep {
    config: LidarSweepConfig,
    pattern: Box<dyn ScanPattern + Send>,
    sampling: Acquisition,
    history: VecDeque<(i64, WorldState)>,
    step_ns: i64,
}

impl LidarSweep {
    pub fn new(
        config: LidarSweepConfig,
        pattern: Box<dyn ScanPattern + Send>,
        step_ns: i64,
    ) -> Result<LidarSweep, String> {
        if step_ns <= 0 {
            return Err("the simulator's step must be positive".into());
        }
        let sampling = Acquisition::new(config.scan_hz)?;
        Ok(LidarSweep {
            config,
            pattern,
            sampling,
            history: VecDeque::new(),
            step_ns,
        })
    }

    /// Whether `sample` is earlier than the pose history: a restarted simulator, whose run starts the history over.
    fn restarts_at(&self, sample: &WorldState) -> bool {
        self.history
            .back()
            .is_some_and(|held| sample.sequence * self.step_ns < held.0)
    }

    /// Keeps `sample` in the pose history; the start (ns) of the sweep it makes due, None when none is due.
    pub fn due(&mut self, sample: &WorldState) -> Result<Option<i64>, String> {
        if self.restarts_at(sample) {
            self.history.clear();
        }
        let sim_ns = sample.sequence * self.step_ns;
        let due = self.sampling.due(sim_ns)?;
        if let Some(last) = self.history.back() {
            if sim_ns <= last.0 {
                return Ok(None);
            }
        }
        self.history.push_back((sim_ns, sample.clone()));
        // POSE_HISTORY_SWEEPS sweeps of poses bound the history, whatever the observation rate.
        let cutoff = sim_ns
            - (POSE_HISTORY_SWEEPS * NS_PER_SECOND as f64 / self.config.scan_hz).round() as i64;
        while self.history.len() > 2 && self.history[1].0 < cutoff {
            self.history.pop_front();
        }
        if !due {
            return Ok(None);
        }
        // A late sample cannot move the scan boundary, or consecutive sweeps would overlap and leave gaps.
        let start = self.sampling.next_ns - 2 * self.sampling.period_ns;
        if start < self.history.front().expect("just pushed").0 {
            return Ok(None);
        }
        Ok(Some(start))
    }

    /// The latest sample at or before `stamp` (simulation ns); None when there is none recent enough.
    fn held(&self, stamp: i64) -> Option<&WorldState> {
        let found = self
            .history
            .iter()
            .rev()
            .find(|held| held.0 <= stamp)
            .map(|held| (held.0, stamp - held.0 > self.config.max_pose_gap_ns));
        match found {
            Some((_, true)) | None => None,
            Some((sim_ns, false)) => self.history.iter().find(|h| h.0 == sim_ns).map(|h| &h.1),
        }
    }

    /// Map simulation firing times onto the wall clock through the pose history bracketing this sweep.
    fn timing(&self, start_ns: i64, offsets_ns: &[i64]) -> Option<(f64, Vec<u32>)> {
        scan_timing(&self.history, start_ns, offsets_ns, self.sampling.period_ns)
    }

    /// The sweep from `start` (simulation ns): its raw cloud, and world-frame truth when publish_truth is set; None on a pose gap.
    pub fn cast(
        &mut self,
        start: i64,
        scene: &LoadedScene,
    ) -> Result<Option<(PointCloud2, Option<PointCloud2>)>, String> {
        let rays = self.pattern.rays(start, self.sampling.period_ns);
        if rays.offsets_ns.is_empty() {
            return Ok(None);
        }
        let interval = (NS_PER_SECOND as f64 / self.config.motion_hz).round() as i64;
        let mut order: Vec<usize> = (0..rays.offsets_ns.len()).collect();
        order.sort_by_key(|&i| rays.offsets_ns[i] / interval);

        let mut raw_points: Vec<[f32; 3]> = Vec::new();
        let mut world_points: Vec<[f32; 3]> = Vec::new();
        let mut times: Vec<i64> = Vec::new();
        let mut lines_out: Vec<u8> = Vec::new();
        let seed = self.config.seed;

        let mut i = 0;
        while i < order.len() {
            let bucket = rays.offsets_ns[order[i]] / interval;
            let mut j = i + 1;
            while j < order.len() && rays.offsets_ns[order[j]] / interval == bucket {
                j += 1;
            }
            let indices = &order[i..j];
            let stamp = start + rays.offsets_ns[indices[0]];
            let Some(state) = self.held(stamp) else {
                return Ok(None);
            };
            let poses_now = poses_by_path(state)?;
            let (origin, rotation) = *poses_now
                .get(&self.config.frame_id)
                .ok_or_else(|| format!("lidar frame {} has no pose", self.config.frame_id))?;
            let body_pos: Vec<Vec3> = scene
                .body_paths
                .iter()
                .map(|path| {
                    poses_now
                        .get(path)
                        .map(|(pos, _)| *pos)
                        .ok_or_else(|| format!("no current pose for body {path}"))
                })
                .collect::<Result<_, String>>()?;
            let body_mat: Vec<Mat3> = scene
                .body_paths
                .iter()
                .map(|path| poses_now[path].1)
                .collect();
            let (plane_pos, plane_mat) =
                scene_cache::posed(&scene.plane_bodies, &scene.plane_local, &poses_now)?;
            let (rounded_pos, rounded_mat) =
                scene_cache::posed(&scene.rounded_bodies, &scene.rounded_local, &poses_now)?;
            let poses = Poses {
                body_pos: &body_pos,
                body_mat: &body_mat,
                plane_pos: &plane_pos,
                plane_mat: &plane_mat,
                rounded_pos: &rounded_pos,
                rounded_mat: &rounded_mat,
            };
            let world_dirs: Vec<Vec3> = indices
                .iter()
                .map(|&idx| rotate(&rotation, &rays.directions[idx]))
                .collect();
            let hits = scene
                .scene
                .cast(&poses, origin, &world_dirs, self.config.max_range);
            // One RNG per bucket (seed, stamp), so a bucket's noise is reproducible.
            let mix = (seed as u64).wrapping_mul(SEED_MIXER) ^ (stamp as u64);
            let mut rng = ChaCha8Rng::seed_from_u64(mix);
            for (k, &idx) in indices.iter().enumerate() {
                let (distance, normal) = hits[k];
                if distance < 0.0 || distance <= self.config.min_range {
                    continue;
                }
                let cos_incidence = world_dirs[k][0] * normal[0]
                    + world_dirs[k][1] * normal[1]
                    + world_dirs[k][2] * normal[2];
                let noisy = self.config.response.measure(
                    distance,
                    cos_incidence,
                    self.config.max_range,
                    &mut rng,
                );
                if noisy < self.config.min_range || noisy > self.config.max_range {
                    continue;
                }
                let direction = rays.directions[idx];
                raw_points.push([
                    (direction[0] * noisy) as f32,
                    (direction[1] * noisy) as f32,
                    (direction[2] * noisy) as f32,
                ]);
                world_points.push([
                    (origin[0] + world_dirs[k][0] * noisy) as f32,
                    (origin[1] + world_dirs[k][1] * noisy) as f32,
                    (origin[2] + world_dirs[k][2] * noisy) as f32,
                ]);
                times.push(rays.offsets_ns[idx]);
                lines_out.push(rays.lines[idx]);
            }
            i = j;
        }

        let Some((stamp_s, offsets_out)) = self.timing(start, &times) else {
            return Ok(None);
        };
        let raw = pointcloud::raw_cloud(
            &raw_points,
            &offsets_out,
            &lines_out,
            &self.config.frame_id,
            stamp_s,
        );
        let world = self.config.publish_truth.then(|| {
            pointcloud::world_cloud(
                &world_points,
                &offsets_out,
                &self.config.world_frame_id,
                stamp_s,
            )
        });
        Ok(Some((raw, world)))
    }
}

fn interp(x: f64, xp: &[i64], fp: &[i64]) -> f64 {
    let x_first = xp[0] as f64;
    let x_last = *xp.last().unwrap() as f64;
    if x <= x_first {
        return fp[0] as f64;
    }
    if x >= x_last {
        return *fp.last().unwrap() as f64;
    }
    let mut i = 0;
    while (xp[i + 1] as f64) < x {
        i += 1;
    }
    let (lo, hi) = (xp[i] as f64, xp[i + 1] as f64);
    let t = (x - lo) / (hi - lo);
    fp[i] as f64 + t * (fp[i + 1] as f64 - fp[i] as f64)
}

/// Each firing's wall-clock offset from the sweep's start, through the pose history bracketing it (start, end); None when that history cannot map them (a gap, a wall clock stepping back, an offset past a u32).
fn scan_timing(
    history: &VecDeque<(i64, WorldState)>,
    start_ns: i64,
    offsets: &[i64],
    duration_ns: i64,
) -> Option<(f64, Vec<u32>)> {
    let end_ns = start_ns + duration_ns;
    let mut window: Vec<(i64, i64)> = Vec::new(); // (sim_ns, wall_ns)
    for (sim_ns, state) in history {
        if *sim_ns <= start_ns {
            window.clear();
        }
        window.push((*sim_ns, measured_ns(state)));
        if *sim_ns >= end_ns {
            break;
        }
    }
    let (first, last) = (*window.first()?, *window.last()?);
    if first.0 > start_ns || last.0 < end_ns {
        return None;
    }
    for pair in window.windows(2) {
        if pair[1].1 < pair[0].1 {
            return None;
        }
    }
    let sim: Vec<i64> = window.iter().map(|(sim_ns, _)| sim_ns - start_ns).collect();
    let wall: Vec<i64> = window.iter().map(|(_, wall_ns)| *wall_ns).collect();
    let elapsed: Vec<i64> = wall.iter().map(|w| w - wall[0]).collect();
    let first_offset = interp(0.0, &sim, &elapsed).round() as i64;
    let origin = wall[0] + first_offset;
    let mut relative = Vec::with_capacity(offsets.len());
    for &offset in offsets {
        let value = interp(offset as f64, &sim, &elapsed).round() as i64 - first_offset;
        if value < 0 || value > u32::MAX as i64 {
            return None;
        }
        relative.push(value as u32);
    }
    Some((origin as f64 / NS_PER_SECOND as f64, relative))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pattern::UniformScan;
    use dimos_sim2_world::unix_time;

    const MS: i64 = 1_000_000;
    // Any ray count: these tests check when sweeps start and how their rays are timed.
    const RAYS_PER_SCAN: usize = 720;
    const ORIGIN: i64 = 1_700_000_000_000_000_000;

    fn sample(sequence: i64, wall_ns: i64) -> WorldState {
        WorldState {
            sequence,
            timestamp: unix_time(wall_ns),
            ..Default::default()
        }
    }

    /// Samples 10 ms of simulation apart, measured at `wall_ms`, as a sweep's pose history holds them.
    fn scan_window(wall_ms: &[i64]) -> VecDeque<(i64, WorldState)> {
        wall_ms
            .iter()
            .enumerate()
            .map(|(tick, wall)| {
                let tick = tick as i64;
                (tick * 10 * MS, sample(tick * 5, ORIGIN + wall * MS))
            })
            .collect()
    }

    fn ms(values: &[i64]) -> Vec<i64> {
        values.iter().map(|v| v * MS).collect()
    }

    #[test]
    fn late_observations_do_not_shift_sweep_boundaries() {
        let config = LidarSweepConfig {
            frame_id: "lidar".into(),
            world_frame_id: "world".into(),
            scan_hz: 10.0,
            motion_hz: 200.0,
            min_range: 0.05,
            max_range: 40.0,
            seed: 0,
            max_pose_gap_ns: 10 * MS,
            publish_truth: false,
            response: ResponseModel::inert(40.0),
        };
        let pattern = UniformScan {
            rays_per_scan: RAYS_PER_SCAN,
            elevations: vec![-0.65, -0.3, 0.0, 0.15],
        };
        let mut sweep = LidarSweep::new(config, Box::new(pattern), 2 * MS).unwrap();
        let mut starts = Vec::new();
        for at in (0..313).step_by(6) {
            if let Some(start) = sweep.due(&sample(at / 2, ORIGIN + at * MS)).unwrap() {
                starts.push(start);
                let (stamp, offsets) = sweep.timing(start, &[0, 99 * MS]).unwrap();
                assert_eq!(stamp, (ORIGIN + start) as f64 / NS_PER_SECOND as f64);
                assert_eq!(offsets, [0, 99 * MS as u32]);
            }
        }
        assert_eq!(starts, [0, 100 * MS, 200 * MS]);
    }

    #[test]
    fn scan_start_and_offsets_follow_the_recorded_samples_at_variable_speed() {
        let window = scan_window(&[0, 20, 190, 200]);
        let (start, offsets) =
            scan_timing(&window, 5 * MS, &ms(&[0, 5, 10, 15, 20]), 20 * MS).unwrap();
        assert_eq!(start, (ORIGIN + 10 * MS) as f64 / NS_PER_SECOND as f64);
        let expected: Vec<u32> = ms(&[0, 10, 95, 180, 185])
            .iter()
            .map(|&v| v as u32)
            .collect();
        assert_eq!(offsets, expected);
    }

    #[test]
    fn an_unrepresentable_scan_is_dropped_and_the_next_one_recovers() {
        // A wall clock that steps back, or one whose sweep outlasts a u32 of nanoseconds.
        for bad_stamp in [-256, 5000] {
            let window = scan_window(&[0, bad_stamp, 5010, 5020]);
            let offsets = ms(&[0, 5, 10]);
            assert!(scan_timing(&window, 0, &offsets, 10 * MS).is_none());
            let (start, relative) = scan_timing(&window, 20 * MS, &offsets, 10 * MS).unwrap();
            assert_eq!(start, (ORIGIN + 5010 * MS) as f64 / NS_PER_SECOND as f64);
            let expected: Vec<u32> = offsets.iter().map(|&v| v as u32).collect();
            assert_eq!(relative, expected);
        }
    }

    #[test]
    fn a_clock_correction_after_the_last_hit_but_inside_the_sweep_drops_the_scan() {
        let window = scan_window(&[0, 10, 20, 5]);
        for hits in [vec![], vec![0, 19 * MS]] {
            assert!(scan_timing(&window, 0, &hits, 30 * MS).is_none());
            assert!(scan_timing(&window, 0, &hits, 20 * MS).is_some());
        }
    }

    #[test]
    fn a_queued_later_clock_correction_does_not_invalidate_completed_firings() {
        let window = scan_window(&[0, 10, 20, 5]);
        let (_, offsets) = scan_timing(&window, 0, &[0, 19 * MS], 19 * MS).unwrap();
        assert_eq!(offsets, [0, 19 * MS as u32]);
    }
}

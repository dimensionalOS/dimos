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

use std::sync::Arc;

use ahash::AHashSet;
use dimos_module::worker_pool;
use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion, Vector3};

use crate::voxel_ray_tracer::{
    batch_local_bounds, chunk_points, emit_points, emit_points_fine, emit_points_flags,
    emit_points_ungated, emit_points_ungated_flags, global_normal_fits, global_normals,
    seed_points, seed_tile, update_map, ChunkKey, Config, Cylinder, FrameHits, LocalBounds, Moved,
    VoxelKey, VoxelMap,
};

pub type Point = (f32, f32, f32);

/// Sensor pose in the world frame, or in odometry under a correction: position plus (x, y, z, w) orientation.
#[derive(Clone, Copy)]
pub struct Pose {
    pub position: Point,
    pub orientation: (f32, f32, f32, f32),
}

/// The per-frame mapping loop shared by the native module and the Python
/// binding. Callers own transport only.
pub struct Mapper {
    config: Config,
    // The mapper owns its worker pool, so its thread setting cannot collide
    // with other components sharing the process.
    pool: Arc<rayon::ThreadPool>,
    map: VoxelMap,
    live: FrameHits,
    batch_points: Vec<Point>,
    batch_origins: Vec<Point>,
    last_registered: Vec<Point>,
    last_origin: Point,
    frame_count: u32,
    /// The world -> odometry transform `add_frame` registers poses under, once one is set.
    correction: Option<Isometry3<f64>>,
}

impl Mapper {
    /// The config must already be validated at the caller's boundary.
    pub fn new(config: Config) -> Self {
        Self {
            pool: worker_pool(config.worker_threads),
            map: VoxelMap::with_support_min(config.support_min),
            config,
            live: FrameHits::default(),
            batch_points: Vec::new(),
            batch_origins: Vec::new(),
            last_registered: Vec::new(),
            last_origin: (0.0, 0.0, 0.0),
            frame_count: 0,
            correction: None,
        }
    }

    pub fn config(&self) -> &Config {
        &self.config
    }

    pub fn map(&self) -> &VoxelMap {
        &self.map
    }

    /// Register a sensor-frame cloud into the world by `pose`, an odometry pose under the
    /// correction if one is set, and fold it into the map.
    pub fn add_frame(&mut self, sensor_points: Vec<Point>, pose: Pose) {
        let pose = match self.correction {
            Some(correction) => corrected(correction, pose),
            None => pose,
        };
        let mut sensor_points = self.pre_trace_subsample(sensor_points);
        register(&mut sensor_points, pose);
        self.ingest(sensor_points, pose.position);
    }

    /// Register the next frames under `correction`, a world -> odometry transform. A change
    /// moves the voxels hit since the last one by new * old^-1.
    pub fn set_correction(&mut self, correction: Isometry3<f64>) -> Moved {
        let Some(old) = self.correction.replace(correction) else {
            self.map.track_live();
            return Moved::default();
        };
        if old == correction {
            return Moved::default();
        }
        self.live = FrameHits::default();
        let delta = (correction * old.inverse()).cast::<f32>();
        let fine = self.config.fine_layer().map(|(divisor, _)| divisor as i32);
        let pool = Arc::clone(&self.pool);
        pool.install(|| self.map.move_live(&delta, self.config.voxel_size, fine))
    }

    /// Fold an already world-frame cloud into the map, raycasting from `origin`.
    pub fn add_frame_world(&mut self, world_points: Vec<Point>, origin: Point) {
        let world_points = self.pre_trace_subsample(world_points);
        self.ingest(world_points, origin);
    }

    /// Every `pre_trace_subsample`th point of a lidar cloud, before any other step.
    fn pre_trace_subsample(&self, points: Vec<Point>) -> Vec<Point> {
        match self.config.pre_trace_subsample {
            0 | 1 => points,
            step => points.into_iter().step_by(step as usize).collect(),
        }
    }

    /// Bulk-seed a world-frame map cloud with no ray tracing, creating only
    /// absent voxels. Returns how many voxels were created.
    pub fn seed_points(&mut self, points: &[Point]) -> usize {
        let pool = Arc::clone(&self.pool);
        pool.install(|| seed_points(&mut self.map, points, &self.config))
    }

    /// Make room for `additional` chunks ahead of a tiled seed load.
    pub fn reserve_chunks(&mut self, additional: usize) {
        self.map.reserve_chunks(additional);
    }

    /// Seed one tile of a partitioned world-frame cloud, the voxels in
    /// `non_premap` as non-premap. Returns how many voxels were created.
    pub fn seed_tile(&mut self, tile: &[Point], non_premap: &AHashSet<VoxelKey>) -> usize {
        let pool = Arc::clone(&self.pool);
        pool.install(|| seed_tile(&mut self.map, tile, non_premap, &self.config))
            .len()
    }

    /// The last frame's sensor origin in the world frame.
    pub fn last_origin(&self) -> Point {
        self.last_origin
    }

    fn ingest(&mut self, points: Vec<Point>, origin: Point) {
        let pool = Arc::clone(&self.pool);
        self.live = pool.install(|| update_map(&mut self.map, origin, &points, &self.config));

        // The batch only feeds the local region bounds, so skip it when the
        // local cadence is disabled.
        if self.config.emit_every > 0 {
            self.batch_points.extend_from_slice(&points);
            self.batch_origins.push(origin);
        }
        self.last_registered = points;
        self.last_origin = origin;
        self.frame_count += 1;
    }

    /// The last frame's world-frame points, for visualization tools.
    pub fn registered_points(&self) -> &[Point] {
        &self.last_registered
    }

    /// Whether the local map is due this frame.
    pub fn local_due(&self) -> bool {
        emit_due(self.frame_count, self.config.emit_every)
    }

    /// Whether the global map is due this frame.
    pub fn global_due(&self) -> bool {
        emit_due(self.frame_count, self.config.global_emit_every)
    }

    /// Whether the map regions viz is due this frame.
    pub fn viz_due(&self) -> bool {
        emit_due(self.frame_count, self.config.viz_emit_every)
    }

    /// The chunks whose emitted points changed since the last take.
    pub fn take_changed_chunks(&mut self) -> AHashSet<ChunkKey> {
        self.map.take_changed_chunks()
    }

    pub fn healthy_chunk_keys(&self) -> impl Iterator<Item = ChunkKey> + '_ {
        self.map.healthy_chunk_keys()
    }

    /// Support-gated centers of the given chunks' healthy voxels, flat triples.
    pub fn chunk_points(&self, chunks: &[ChunkKey]) -> Vec<f32> {
        let pool = Arc::clone(&self.pool);
        pool.install(|| chunk_points(&self.map, self.config.voxel_size, chunks))
    }

    /// Cylinder over the batched frames, consuming the batch. An empty batch
    /// yields a zero-radius region at the last origin.
    pub fn take_local_bounds(&mut self) -> Cylinder {
        let bounds = if self.batch_origins.is_empty() {
            let (x, y, z) = self.last_origin;
            Cylinder {
                cx: x,
                cy: y,
                radius: 0.0,
                z_min: z,
                z_max: z,
            }
        } else {
            let margin = self.config.shadow_depth + self.config.voxel_size;
            batch_local_bounds(
                &self.batch_points,
                &self.batch_origins,
                self.config.region_percentile,
                margin,
            )
        };
        self.batch_points.clear();
        self.batch_origins.clear();
        bounds
    }

    /// Every healthy voxel plus this frame's live voxels, one point each, flat triples.
    pub fn global_points(&self) -> Vec<f32> {
        self.pool
            .install(|| emit_points_ungated(&self.map, self.config.voxel_size, &self.live.coarse))
    }

    /// `global_points` as flat (x, y, z, flags) quads.
    pub fn global_points_flags(&self) -> Vec<f32> {
        self.pool.install(|| {
            emit_points_ungated_flags(&self.map, self.config.voxel_size, &self.live.coarse)
        })
    }

    /// Support-gated healthy voxels within `bounds`, plus live voxels, one point each,
    /// flat triples.
    pub fn local_points(&self, bounds: &LocalBounds) -> Vec<f32> {
        self.pool.install(|| {
            emit_points(
                &self.map,
                self.config.voxel_size,
                Some(bounds),
                &self.live.coarse,
            )
        })
    }

    /// `local_points` as flat (x, y, z, flags) quads.
    pub fn local_points_flags(&self, bounds: &LocalBounds) -> Vec<f32> {
        self.pool.install(|| {
            emit_points_flags(
                &self.map,
                self.config.voxel_size,
                Some(bounds),
                &self.live.coarse,
            )
        })
    }

    /// Fine cells within `bounds` under the same gates as `local_points`, or
    /// None when the fine layer is off.
    pub fn fine_points(&self, bounds: &LocalBounds) -> Option<Vec<f32>> {
        let (divisor, _) = self.config.fine_layer()?;
        Some(self.pool.install(|| {
            emit_points_fine(
                &self.map,
                self.config.voxel_size,
                divisor,
                Some(bounds),
                &self.live.fine,
            )
        }))
    }

    /// Positions and normals of every healthy voxel, fitting stale normals for
    /// the output. Visualization only.
    pub fn normals(&self) -> (Vec<f32>, Vec<f32>) {
        self.pool
            .install(|| global_normals(&self.map, self.config.voxel_size))
    }

    /// Positions, normals, and smallest eigenvalues from a fresh whole-map
    /// pooled fit. Visualization only.
    pub fn normal_fits(&self) -> (Vec<f32>, Vec<f32>, Vec<f32>) {
        self.pool
            .install(|| global_normal_fits(&self.map, self.config.voxel_size))
    }

    /// Reset to an empty map, keeping the config.
    pub fn clear(&mut self) {
        self.map.clear();
        self.live = FrameHits::default();
        self.batch_points.clear();
        self.batch_origins.clear();
        self.last_registered.clear();
        self.last_origin = (0.0, 0.0, 0.0);
        self.frame_count = 0;
        self.correction = None;
    }
}

/// `pose` under `correction`.
fn corrected(correction: Isometry3<f64>, pose: Pose) -> Pose {
    let (px, py, pz) = pose.position;
    let (qx, qy, qz, qw) = pose.orientation;
    let odom = Isometry3::from_parts(
        Translation3::new(px as f64, py as f64, pz as f64),
        UnitQuaternion::from_quaternion(Quaternion::new(
            qw as f64, qx as f64, qy as f64, qz as f64,
        )),
    );
    let world = correction * odom;
    let translation = world.translation.vector;
    let rotation = world.rotation.quaternion();
    Pose {
        position: (
            translation.x as f32,
            translation.y as f32,
            translation.z as f32,
        ),
        orientation: (
            rotation.i as f32,
            rotation.j as f32,
            rotation.k as f32,
            rotation.w as f32,
        ),
    }
}

/// Map points into the world frame by the pose, in place.
pub fn register(points: &mut [Point], pose: Pose) {
    let (px, py, pz) = pose.position;
    let (qx, qy, qz, qw) = pose.orientation;
    let translation = Vector3::new(px, py, pz);
    let rot = UnitQuaternion::from_quaternion(Quaternion::new(qw, qx, qy, qz)).to_rotation_matrix();
    for p in points.iter_mut() {
        let w = rot * Vector3::new(p.0, p.1, p.2) + translation;
        *p = (w.x, w.y, w.z);
    }
}

/// Whether the Nth-frame output fires this frame. Zero disables it.
fn emit_due(frame_count: u32, every: u32) -> bool {
    every != 0 && frame_count.is_multiple_of(every)
}

#[cfg(test)]
mod tests {
    use super::*;

    const IDENTITY: (f32, f32, f32, f32) = (0.0, 0.0, 0.0, 1.0);

    fn config() -> Config {
        Config {
            voxel_size: 1.0,
            fine_divisor: 0,
            emit_fine: false,
            max_range: 100.0,
            pre_trace_subsample: 1,
            ray_subsample: 1,
            shadow_depth: 2.0,
            grace_depth: 0.0,
            min_health: 0,
            max_health: 1,
            graze_cos: 0.5,
            graze_recent_frames: u32::MAX,
            support_min: 0,
            emit_every: 1,
            global_emit_every: 1,
            region_percentile: 95.0,
            world_frame: "world".to_string(),
            odom_frame: String::new(),
            tf_match_tolerance_s: 0.1,
            max_cloud_age_s: 0.0,
            tf_wait_timeout_s: 0.05,
            worker_threads: 4,
            region_m: 4.0,
            viz_cell_m: 4.0,
            viz_emit_every: 0,
            viz_sweep_cells: 0,
        }
    }

    #[test]
    fn add_frame_registers_by_pose() {
        let mut mapper = Mapper::new(config());
        // Yaw 90 deg: sensor +x becomes world +y. Sensor at (10, 0, 0).
        let half = 2.0_f32.sqrt() / 2.0;
        let pose = Pose {
            position: (10.0, 0.0, 0.0),
            orientation: (0.0, 0.0, half, half),
        };
        mapper.add_frame(vec![(3.5, -0.5, 0.5)], pose);
        let world = mapper.registered_points();
        assert!((world[0].0 - 10.5).abs() < 1e-5);
        assert!((world[0].1 - 3.5).abs() < 1e-5);
        let global = mapper.global_points();
        assert_eq!(global.len(), 3);
        for (got, want) in global.iter().zip([10.5, 3.5, 0.5]) {
            assert!((got - want).abs() < 1e-5, "{global:?}");
        }
    }

    #[test]
    fn each_cloud_is_traced_from_its_own_sensor_origin() {
        // Clouds from two sensors interleave on one input; each pose is that cloud's frame at its stamp.
        let at = |x: f32| Pose {
            position: (x, 0.0, 0.0),
            orientation: IDENTITY,
        };
        let wall = (5.5, 0.5, 0.5);
        for (origin, cleared) in [(10.0, true), (0.0, false)] {
            let mut mapper = Mapper::new(config());
            mapper.add_frame(vec![wall], at(0.0));
            // a return at world (2.5, 0.5, 0.5): from x = 10 the ray crosses the wall's voxel, from x = 0 it does not
            mapper.add_frame(vec![(2.5 - origin, 0.5, 0.5)], at(origin));
            assert_eq!(mapper.last_origin(), (origin, 0.0, 0.0));
            let global = mapper.global_points();
            let has_wall = global.chunks(3).any(|p| (p[0], p[1], p[2]) == wall);
            assert_eq!(has_wall, !cleared, "sensor at x = {origin}: {global:?}");
        }
    }

    #[test]
    fn world_frame_add_skips_registration() {
        let mut mapper = Mapper::new(config());
        mapper.add_frame_world(vec![(5.5, 0.5, 0.5)], (0.0, 0.0, 0.0));
        assert_eq!(mapper.registered_points(), &[(5.5, 0.5, 0.5)]);
        assert_eq!(mapper.global_points(), vec![5.5, 0.5, 0.5]);
    }

    #[test]
    fn identity_pose_is_passthrough() {
        let mut mapper = Mapper::new(config());
        let pose = Pose {
            position: (0.0, 0.0, 0.0),
            orientation: IDENTITY,
        };
        mapper.add_frame(vec![(5.5, 0.5, 0.5)], pose);
        assert_eq!(mapper.registered_points(), &[(5.5, 0.5, 0.5)]);
        assert_eq!(mapper.global_points(), vec![5.5, 0.5, 0.5]);
    }

    #[test]
    fn take_local_bounds_consumes_batch_and_falls_back_to_last_origin() {
        let mut mapper = Mapper::new(config());
        let pose = Pose {
            position: (1.0, 2.0, 3.0),
            orientation: IDENTITY,
        };
        mapper.add_frame(vec![(2.0, 0.5, 0.5)], pose);
        let c = mapper.take_local_bounds();
        assert_eq!((c.cx, c.cy), (1.0, 2.0));
        assert!(c.radius > 0.0);

        // Batch consumed: the next call has nothing and centers on the pose.
        let c = mapper.take_local_bounds();
        assert_eq!((c.cx, c.cy, c.radius), (1.0, 2.0, 0.0));
        assert_eq!((c.z_min, c.z_max), (3.0, 3.0));
    }

    #[test]
    fn cadence_follows_config() {
        let cfg = Config {
            emit_every: 2,
            global_emit_every: 3,
            ..config()
        };
        let mut mapper = Mapper::new(cfg);
        let pose = Pose {
            position: (0.0, 0.0, 0.0),
            orientation: IDENTITY,
        };
        let mut dues = Vec::new();
        for _ in 0..6 {
            mapper.add_frame(vec![(5.5, 0.5, 0.5)], pose);
            dues.push((mapper.local_due(), mapper.global_due()));
        }
        assert_eq!(
            dues,
            vec![
                (false, false),
                (true, false),
                (false, true),
                (true, false),
                (false, false),
                (true, true),
            ]
        );
    }

    #[test]
    fn zero_cadence_disables_emits() {
        let cfg = Config {
            emit_every: 0,
            global_emit_every: 0,
            ..config()
        };
        let mut mapper = Mapper::new(cfg);
        let pose = Pose {
            position: (0.0, 0.0, 0.0),
            orientation: IDENTITY,
        };
        for _ in 0..4 {
            mapper.add_frame(vec![(5.5, 0.5, 0.5)], pose);
            assert_eq!((mapper.local_due(), mapper.global_due()), (false, false));
        }
    }

    #[test]
    fn seed_points_emits_without_batching_regions() {
        let mut mapper = Mapper::new(config());
        assert_eq!(mapper.seed_points(&[(5.5, 0.5, 0.5), (6.5, 0.5, 0.5)]), 2);

        assert_eq!(mapper.global_points().len(), 6);
        let bounds = LocalBounds {
            origin_x: 5.0,
            origin_y: 0.0,
            r_xy_max_sq: 100.0,
            z_min: -5.0,
            z_max: 5.0,
        };
        assert_eq!(mapper.local_points(&bounds).len(), 6);

        let c = mapper.take_local_bounds();
        assert_eq!(c.radius, 0.0, "a seed must not feed the region batch");

        assert_eq!(mapper.seed_points(&[(5.5, 0.5, 0.5)]), 0);
    }

    /// local_points applies the support gate. global_points stays unfiltered.
    #[test]
    fn local_points_apply_support_gate() {
        let cfg = Config {
            support_min: 3,
            ..config()
        };
        let mut mapper = Mapper::new(cfg);
        let mut cloud: Vec<Point> = Vec::new();
        for x in 0..3 {
            for y in 0..3 {
                cloud.push((x as f32 + 0.5, y as f32 + 0.5, 0.5));
            }
        }
        cloud.push((20.5, 20.5, 0.5));
        assert_eq!(mapper.seed_points(&cloud), 10);

        let everywhere = Cylinder {
            cx: 0.0,
            cy: 0.0,
            radius: 100.0,
            z_min: -1.0,
            z_max: 10.0,
        }
        .bounds();
        assert_eq!(
            mapper.local_points(&everywhere).len(),
            27,
            "isolated seed gated out"
        );
        assert_eq!(mapper.global_points().len(), 30);
    }

    fn sorted_points(flat: &[f32]) -> Vec<[f32; 3]> {
        let mut points: Vec<[f32; 3]> = flat.chunks(3).map(|p| [p[0], p[1], p[2]]).collect();
        points.sort_by(|a, b| a.partial_cmp(b).unwrap());
        points
    }

    fn assert_near(got: &[[f32; 3]], want: &[[f32; 3]]) {
        assert_eq!(got.len(), want.len(), "{got:?}");
        for (got_point, want_point) in got.iter().zip(want) {
            assert!(
                got_point
                    .iter()
                    .zip(want_point)
                    .all(|(a, b)| (a - b).abs() < 1e-5),
                "{got:?}"
            );
        }
    }

    #[test]
    fn a_correction_change_moves_live_voxels_and_leaves_seeded_ones() {
        let mut mapper = Mapper::new(config());
        mapper.seed_points(&[(0.5, 0.5, 0.5)]);
        mapper.set_correction(Isometry3::identity());
        mapper.add_frame_world(vec![(0.75, 0.25, 0.5)], (0.5, 5.5, 0.5));
        mapper.add_frame_world(vec![(5.25, 0.25, 0.75)], (5.5, 5.5, 0.5));

        let yaw_and_shift = Isometry3::new(
            Vector3::new(10.0, 0.0, 0.0),
            Vector3::z() * std::f64::consts::FRAC_PI_2,
        );
        assert_eq!(mapper.set_correction(yaw_and_shift).voxels, 1);
        assert_near(
            &sorted_points(&mapper.global_points()),
            &[[0.625, 0.375, 0.5], [9.75, 5.25, 0.75]],
        );
    }

    #[test]
    fn only_voxels_hit_since_the_last_change_move() {
        let mut mapper = Mapper::new(config());
        let along_x = |x: f64| Isometry3::translation(x, 0.0, 0.0);
        mapper.set_correction(along_x(0.0));
        mapper.add_frame_world(vec![(0.5, 0.5, 0.5)], (0.5, 5.5, 0.5));
        assert_eq!(mapper.set_correction(along_x(10.0)).voxels, 1);
        mapper.add_frame_world(vec![(0.5, 2.5, 0.5)], (0.5, 5.5, 0.5));
        assert_eq!(mapper.set_correction(along_x(30.0)).voxels, 1);
        assert_near(
            &sorted_points(&mapper.global_points()),
            &[[10.5, 0.5, 0.5], [20.5, 2.5, 0.5]],
        );
    }

    #[test]
    fn a_correction_past_the_key_range_leaves_live_voxels_in_place() {
        let mut mapper = Mapper::new(config());
        mapper.set_correction(Isometry3::identity());
        mapper.add_frame_world(vec![(0.5, 0.5, 0.5)], (0.5, 5.5, 0.5));
        mapper.set_correction(Isometry3::translation(f64::NAN, 1e12, 0.0));
        assert_near(&sorted_points(&mapper.global_points()), &[[0.5, 0.5, 0.5]]);
    }

    #[test]
    fn a_move_carries_fine_cells_and_the_surface_normal() {
        let mut mapper = Mapper::new(Config {
            fine_divisor: 2,
            ..config()
        });
        mapper.set_correction(Isometry3::identity());
        let patch: Vec<Point> = [(5.2, 5.2), (5.7, 5.2), (5.2, 5.7), (5.7, 5.7)]
            .into_iter()
            .map(|(x, y)| (x, y, 5.25))
            .collect();
        mapper.add_frame_world(patch, (5.45, 5.45, 9.0));

        // a quarter turn about x: (x, y, z) becomes (x, -z, y), so the floor patch stands up as a wall
        let roll = Isometry3::new(Vector3::zeros(), Vector3::x() * std::f64::consts::FRAC_PI_2);
        assert_eq!(mapper.set_correction(roll).voxels, 1);
        let everywhere = LocalBounds {
            origin_x: 0.0,
            origin_y: 0.0,
            r_xy_max_sq: 1e6,
            z_min: -100.0,
            z_max: 100.0,
        };
        assert_near(
            &sorted_points(&mapper.fine_points(&everywhere).unwrap()),
            &[
                [5.25, -5.25, 5.25],
                [5.25, -5.25, 5.75],
                [5.75, -5.25, 5.25],
                [5.75, -5.25, 5.75],
            ],
        );
        let (_, normals) = mapper.normals();
        assert!(normals[1].abs() > 0.99, "{normals:?}");
    }

    #[test]
    fn add_frame_registers_the_odometry_pose_under_the_correction() {
        let mut mapper = Mapper::new(config());
        mapper.set_correction(Isometry3::new(
            Vector3::new(10.0, 0.0, 0.0),
            Vector3::z() * std::f64::consts::FRAC_PI_2,
        ));
        let odometry = Pose {
            position: (1.0, 2.0, 3.0),
            orientation: IDENTITY,
        };
        mapper.add_frame(vec![(1.0, 0.0, 0.0)], odometry);
        // (2, 2, 3) in odometry, turned a quarter about z is (-2, 2, 3), then moved by (10, 0, 0)
        let world = mapper.registered_points()[0];
        assert!(
            (world.0 - 8.0).abs() < 1e-5
                && (world.1 - 2.0).abs() < 1e-5
                && (world.2 - 3.0).abs() < 1e-5
        );
        let origin = mapper.last_origin();
        assert!(
            (origin.0 - 8.0).abs() < 1e-5
                && (origin.1 - 1.0).abs() < 1e-5
                && (origin.2 - 3.0).abs() < 1e-5
        );
    }

    #[test]
    fn fine_points_none_when_layer_off() {
        let mut mapper = Mapper::new(config());
        let pose = Pose {
            position: (0.0, 0.0, 0.0),
            orientation: IDENTITY,
        };
        mapper.add_frame(vec![(5.5, 0.5, 0.5)], pose);
        let bounds = LocalBounds {
            origin_x: 0.0,
            origin_y: 0.0,
            r_xy_max_sq: 1e6,
            z_min: -10.0,
            z_max: 10.0,
        };
        assert!(mapper.fine_points(&bounds).is_none());

        let mut fine = Mapper::new(Config {
            fine_divisor: 2,
            ..config()
        });
        fine.add_frame(vec![(5.1, 0.1, 0.1)], pose);
        assert_eq!(fine.fine_points(&bounds).unwrap(), vec![5.25, 0.25, 0.25]);
    }
}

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

mod body_usd;
mod msg_convert;

use body_usd::{BodyUsds, SessionSettings};
use dim_slam::usd_point_mask::{Body, BodyMask, Mode as MaskMode, Options, Transform};
use dim_slam::{
    CameraConfig, DeskewConfig, DimSlamCore, DimSlamCoreConfig, ImuConfig, InitialStds,
    LidarConfig, ProcessNoise, SourceConfig, SourceKind,
};
use dimos_module::lcm_msgs::nav_msgs::Odometry;
use dimos_module::lcm_msgs::sensor_msgs::{CameraInfo, Image, Imu, JointState, PointCloud2};
use dimos_module::{native_config, run_with_transport, Input, Module, Output, Tf};
use msg_convert::{
    tf_lookup, to_camera_model, to_deskewed_cloud_msg, to_estimate, to_image_frame, to_imu_sample,
    to_lidar_scan, to_odometry_msg, to_point_cloud2, to_transform, with_label_field,
};
use serde::{Deserialize, Serialize};

/// Per-axis variances. For a pose x/y/z are metres and roll/pitch/yaw radians; for a twist
/// they are the linear (m/s) and angular (rad/s) rates about the same axes.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
struct Covariance {
    x: f64,
    y: f64,
    z: f64,
    roll: f64,
    pitch: f64,
    yaw: f64,
}

impl Covariance {
    fn to_array(&self) -> [f64; 6] {
        [self.x, self.y, self.z, self.roll, self.pitch, self.yaw]
    }
}

/// One external odometry source, identified by the transform its estimates carry.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
struct OdomSourceConfig {
    parent_frame_id: String,
    child_frame_id: String,
    kind: SourceKind,
    pose_variances: Covariance,
    twist_variances: Covariance,
    still_variance: f64,
    still_speed: f64,
    still_angular_speed: f64,
}

/// The local map lidar scans are matched against.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
struct MapConfig {
    spacing: f64,
    cube: f32,
    capacity: usize,
    seed_points: usize,
    grow_min_points: usize,
    /// Neighbors from the full search in its original order; off: a pruned search finding the same neighbors.
    unpruned_neighbor_order: bool,
}

impl MapConfig {
    fn core(&self) -> dim_slam::MapConfig {
        dim_slam::MapConfig {
            spacing: self.spacing,
            cube: self.cube,
            capacity: self.capacity,
            seed_points: self.seed_points,
            grow_min_points: self.grow_min_points,
            point_lio_neighbor_order: self.unpruned_neighbor_order,
        }
    }
}

/// The robot's body, cut from each deskewed scan where the joint states pose it at the scan's end.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
enum BodyMaskMode {
    /// The body's points are dropped from deskewed_cloud.
    #[default]
    Filter,
    /// Every point is kept, with a label field: 0 off the body, k on the k-th link of `["enum",[...]]`.
    Label,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
struct BodyMaskConfig {
    enabled: bool,
    mode: BodyMaskMode,
    /// Where python says to fetch the robot's USDs: zenoh session, key prefix, and the namespace modules are asked at/below.
    session: SessionSettings,
    key_prefix: String,
    namespace: String,
    /// m added around every collision shape.
    padding_m: f64,
    /// Links to cut; empty cuts every link with collision geometry.
    links: Vec<String>,
    /// s of joint states kept to interpolate between.
    keep_s: f64,
}

#[native_config]
struct DimSlamConfig {
    /// Empty runs no cameras: lidar, IMU and odometry sources only.
    camera_mode: String,
    /// In cuVSLAM's index order: the rig cameras first (two for stereo, the whole list for
    /// multisensor, one otherwise), then any settings-only streams such as an rgbd depth
    /// camera. Empty discovers the rig off camera_info; multisensor requires the list.
    cameras: Vec<CameraConfig>,
    use_gpu: bool,
    rig_frame_id: String,
    map_frame_id: String,
    covariance_gate_translation_std: f64,
    speed_gate_max_linear: f64,
    speed_gate_max_angular: f64,
    max_skew_ms: f64,
    /// s: anything waiting (images, IMU samples, scans) is dropped this far behind the newest of its kind.
    max_wait_s: f64,
    /// Trust in the in-process visual odometry source.
    visual_odom_pose_variances: Covariance,

    odom_frame_id: String,
    output_frame_id: String,
    publish_tf: bool,
    /// Each an equal measurement with its own biases; all of them level the filter.
    imus: Vec<ImuConfig>,
    lidars: Vec<LidarConfig>,
    /// External sources, each identified by the transform its estimates carry.
    odom_sources: Vec<OdomSourceConfig>,
    process_noise: ProcessNoise,
    standard_gravity: f64,
    initial_gravity_estimate: f64,
    initial_stds: InitialStds,
    map: MapConfig,
    outlier_rejection_allowed_variance: f64,
    max_position_m: f64,
    per_dimension_error_variance: Covariance,
    /// Publish every this many poses the filter makes (1 = all), for lidars split into short slices.
    #[validate(range(min = 1))]
    publish_every: u32,
    /// Publish the estimate at the stamp of each input message with this frame_id ("": the frame with the most of the last recent_window messages).
    publish_with: String,
    /// Input messages that pick the busiest frame, and sweeps that set a lidar's usual latency.
    #[validate(range(min = 1))]
    recent_window: usize,
    /// Or publish the estimate at the wall clock's now every this many seconds (0 off); never both.
    publish_freq_sec: f64,
    warn_throttle_s: f64,
    /// Each scan deskewed onto `deskewed_cloud`.
    deskew: DeskewConfig,
    body_mask: BodyMaskConfig,
    /// Every this many scans, log the handlers' time and the inputs' age on arrival; 0 never.
    stats_every_scans: u64,
    /// CPUs the process runs on (Linux); empty leaves it to the scheduler.
    cpus: Vec<usize>,
}

impl DimSlamConfig {
    fn core(&self) -> DimSlamCoreConfig {
        let defaults = DimSlamCoreConfig::default();
        DimSlamCoreConfig {
            camera_mode: if self.camera_mode.is_empty() {
                defaults.camera_mode
            } else {
                self.camera_mode.clone()
            },
            cameras: self.cameras.clone(),
            use_gpu: self.use_gpu,
            rig_frame_id: self.rig_frame_id.clone(),
            map_frame_id: self.map_frame_id.clone(),
            covariance_gate_translation_std: self.covariance_gate_translation_std,
            speed_gate_max_linear: self.speed_gate_max_linear,
            speed_gate_max_angular: self.speed_gate_max_angular,
            max_skew_ms: self.max_skew_ms,
            max_wait_s: self.max_wait_s,
            visual_odom_pose_variances: self.visual_odom_pose_variances.to_array(),
            odom_frame_id: self.odom_frame_id.clone(),
            output_frame_id: self.output_frame_id.clone(),
            imus: self.imus.clone(),
            lidars: self.lidars.clone(),
            odom_sources: self
                .odom_sources
                .iter()
                .map(|source| SourceConfig {
                    parent_frame_id: source.parent_frame_id.clone(),
                    child_frame_id: source.child_frame_id.clone(),
                    kind: source.kind,
                    pose_variances: source.pose_variances.to_array(),
                    twist_variances: source.twist_variances.to_array(),
                    still_variance: source.still_variance,
                    still_speed: source.still_speed,
                    still_angular_speed: source.still_angular_speed,
                })
                .collect(),
            process_noise: self.process_noise,
            standard_gravity: self.standard_gravity,
            initial_gravity_estimate: self.initial_gravity_estimate,
            initial_stds: self.initial_stds,
            map: self.map.core(),
            outlier_rejection_allowed_variance: self.outlier_rejection_allowed_variance,
            max_position_m: self.max_position_m,
            per_dimension_error_variance: self.per_dimension_error_variance.to_array(),
            publish_every: self.publish_every,
            warn_throttle_s: self.warn_throttle_s,
            deskew: self.deskew.clone(),
        }
    }
}

/// What `stats_every_scans` reports: handler seconds and arrival ages, per input, since the last report.
#[derive(Default)]
struct Stats {
    scans: u64,
    scan_s: f64,
    scan_max_s: f64,
    scan_age_s: f64,
    imus: u64,
    imu_s: f64,
    imu_age_s: f64,
    /// s, each scan's age when it arrived and each published pose's age as it goes out (its stamp is its scan's end).
    scan_ages: Vec<f64>,
    pose_ages: Vec<f64>,
}

/// The `q` quantile of `values` (sorted in place), in ms.
fn quantile_ms(values: &mut [f64], q: f64) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values.sort_by(f64::total_cmp);
    1e3 * values[((values.len() - 1) as f64 * q).round() as usize]
}

#[derive(Module)]
#[module(setup = init, teardown = report)]
struct DimSlam {
    #[input(decode = CameraInfo::decode)]
    camera_info: Input<CameraInfo>,
    /// Every camera, told apart by frame_id.
    #[input(decode = Image::decode)]
    image: Input<Image>,
    /// Feeds depth_cloud, and is tracked against in rgbd.
    #[input(decode = Image::decode)]
    depth_image: Input<Image>,
    /// Only needed when depth has to be reprojected onto the rig camera.
    #[input(decode = CameraInfo::decode)]
    depth_camera_info: Input<CameraInfo>,
    /// Every lidar, told apart by frame_id.
    #[input(decode = PointCloud2::decode)]
    lidar: Input<PointCloud2>,
    /// Every IMU, told apart by frame_id.
    #[input(decode = Imu::decode)]
    imu: Input<Imu>,
    #[input(decode = Odometry::decode)]
    odom_sources: Input<Odometry>,
    /// Poses the body mask; any rate (a standing robot may send one a second).
    #[input(decode = JointState::decode)]
    joint_state: Input<JointState>,
    #[output(encode = Odometry::encode)]
    odometry: Output<Odometry>,
    /// Range-gated depth points, in the depth frame.
    #[output(encode = PointCloud2::encode)]
    depth_cloud: Output<PointCloud2>,
    #[output(encode = PointCloud2::encode)]
    deskewed_cloud: Output<PointCloud2>,
    #[tf]
    tf: Tf,
    #[config]
    config: DimSlamConfig,

    /// Shared with the timed publisher (publish_freq_sec).
    slam: SharedSlam,
    stats: Stats,
    /// The body, until tf places output_frame_id in its root link, and the joint states that came meanwhile.
    unplaced_body: Option<Body>,
    early_joint_states: Vec<(i64, Vec<(String, f64)>)>,
    /// The robot's composed USD as it is fetched, the generation the body was built from, and its label names.
    body_usds: Option<BodyUsds>,
    /// The fetch's open, until it finishes.
    body_usds_opening: Option<tokio::sync::oneshot::Receiver<Result<BodyUsds, String>>>,
    body_generation: u64,
    label_names: Vec<String>,
    /// A body has been handed to the filter; until then deskewed scans are not published (they'd hold the body).
    body_placed: bool,
    unmasked_scans_dropped: u64,
    /// Per lidar frame: its newest sweep's stamp (ns) and the time between its sweeps (s), to tell when it's behind.
    sweep_clock: std::collections::HashMap<String, SweepClock>,
    /// Sweeps skipped because a newer one of the same lidar was already out (the filter had fallen behind).
    stale_sweeps_skipped: u64,
    /// Which input frame sends the most messages, to publish with when publish_with is unset.
    frame_rates: FrameRates,
    /// The filter's recent states for the timed publisher, refreshed when they change; it never waits on a sweep.
    locator: SharedLocator,
    locator_at: Option<f64>,
}

impl DimSlam {
    async fn init(&mut self) {
        pin_to(&self.config.cpus);
        let slam = DimSlamCore::new(self.config.core());
        match slam {
            Ok(slam) => {
                *lock(&self.slam) = Some(slam);
                if self.config.publish_freq_sec > 0.0 {
                    if !self.config.publish_with.is_empty() {
                        tracing::warn!(publish_with = %self.config.publish_with, "publish_with ignored: publish_freq_sec is set");
                    }
                    spawn_timed_publisher(
                        self.locator.clone(),
                        self.odometry.clone(),
                        self.tf.clone(),
                        self.config.publish_tf,
                        self.config.publish_freq_sec,
                    );
                }
            }
            Err(error) => {
                tracing::error!(%error, "dim_slam config refused; every input is dropped")
            }
        }
        let mask = &self.config.body_mask;
        if mask.enabled {
            // Opened once off the input loop; the fetcher then picks up the robot's USD whenever it is published.
            let (opened, opening) = tokio::sync::oneshot::channel();
            let (session, key_prefix, namespace) = (
                mask.session.clone(),
                mask.key_prefix.clone(),
                mask.namespace.clone(),
            );
            let cpus = self.config.cpus.clone();
            tokio::spawn(async move {
                let result = BodyUsds::start(&session, &key_prefix, &namespace).await;
                // its session's threads were spawned meanwhile; keep them off the filter's core
                pin_to(&cpus);
                let _ = opened.send(result);
            });
            self.body_usds_opening = Some(opening);
        }
    }

    /// Takes the USD fetch once its open finished; until then (or after a failed open) sweeps stay out of the map.
    fn take_opened_body_usds(&mut self) {
        let Some(opening) = self.body_usds_opening.as_mut() else {
            return;
        };
        let result = match opening.try_recv() {
            Err(tokio::sync::oneshot::error::TryRecvError::Empty) => return,
            Ok(result) => result,
            Err(tokio::sync::oneshot::error::TryRecvError::Closed) => {
                Err("the open task ended without a result".to_string())
            }
        };
        self.body_usds_opening = None;
        let mask = &self.config.body_mask;
        match result {
            Ok(usds) => {
                tracing::info!(namespace = %mask.namespace, key_prefix = %mask.key_prefix, "body mask: fetching the robot's USDs");
                self.body_usds = Some(usds);
            }
            Err(error) => {
                tracing::error!(%error, "body mask: cannot fetch the robot's USDs; sweeps stay out of the map")
            }
        }
    }

    /// Rebuilds the body when a newer composed USD arrived (a part joined), then places it.
    fn refresh_body(&mut self) {
        let Some(usds) = self.body_usds.as_ref().map(|body| &body.usds) else {
            return;
        };
        if usds.generation() == self.body_generation {
            return;
        }
        let Some(composed) = usds.composed() else {
            return;
        };
        self.body_generation = composed.generation;
        let mask = &self.config.body_mask;
        let links = (!mask.links.is_empty()).then(|| mask.links.clone());
        match Body::from_usd(
            &composed.usda,
            &Options {
                padding_m: mask.padding_m,
                links,
            },
        ) {
            Ok(body) => {
                tracing::info!(
                    shapes = body.shape_count(),
                    links = body.label_names().len(),
                    root = body.root_link(),
                    generation = composed.generation,
                    mounted = composed.mounted.len(),
                    "body mask loaded from the composed USD"
                );
                self.label_names = body.label_names().to_vec();
                self.unplaced_body = Some(body);
                self.place_body();
            }
            Err(error) => {
                tracing::error!(%error, generation = composed.generation, "body mask refused this composed USD")
            }
        }
    }

    /// Hands the body to the filter once output_frame_id is placed in its root link (at once when they match).
    fn place_body(&mut self) {
        let shared = self.slam.clone();
        let mut guard = lock(&shared);
        let (Some(body), Some(slam)) = (self.unplaced_body.as_ref(), guard.as_mut()) else {
            return;
        };
        let root_from_output = if body.root_link() == self.config.output_frame_id {
            Transform::IDENTITY
        } else {
            let Some(pose) = tf_lookup(&self.tf)(body.root_link(), &self.config.output_frame_id)
            else {
                return;
            };
            let q = pose.rotation;
            Transform::from_translation_quaternion(
                pose.translation.vector.into(),
                [q.i, q.j, q.k, q.w],
            )
        };
        let Some(body) = self.unplaced_body.take() else {
            return;
        };
        let mode = match self.config.body_mask.mode {
            BodyMaskMode::Filter => MaskMode::Filter,
            BodyMaskMode::Label => MaskMode::Label,
        };
        slam.set_body_mask(
            BodyMask::new(body, root_from_output, self.config.body_mask.keep_s),
            mode,
        );
        self.body_placed = true;
        for (stamp_ns, positions) in self.early_joint_states.drain(..) {
            slam.push_joint_state(stamp_ns, positions);
        }
    }

    async fn handle_joint_state(&mut self, msg: JointState) {
        let stamp_ns = stamp_of(&msg.header);
        let positions: Vec<(String, f64)> = msg.name.into_iter().zip(msg.position).collect();
        self.take_opened_body_usds();
        self.refresh_body();
        if self.unplaced_body.is_some() {
            self.early_joint_states.push((stamp_ns, positions));
            self.place_body();
            return;
        }
        if let Some(slam) = lock(&self.slam).as_mut() {
            slam.push_joint_state(stamp_ns, positions);
        }
    }

    async fn handle_camera_info(&mut self, info: CameraInfo) {
        if !self.cameras_on(&info.header.frame_id) {
            return;
        }
        if let Some(slam) = lock(&self.slam).as_mut() {
            slam.handle_camera_info(to_camera_model(info), &tf_lookup(&self.tf));
        }
    }

    async fn handle_image(&mut self, img: Image) {
        if !self.cameras_on(&img.header.frame_id) {
            return;
        }
        let (frame_id, stamp_ns) = (img.header.frame_id.clone(), stamp_of(&img.header));
        if let Some(slam) = lock(&self.slam).as_mut() {
            slam.handle_image(to_image_frame(img), &tf_lookup(&self.tf));
        }
        self.publish(&frame_id, stamp_ns).await;
    }

    async fn handle_depth_image(&mut self, img: Image) {
        if !self.cameras_on(&img.header.frame_id) {
            return;
        }
        let (frame_id, stamp_ns) = (img.header.frame_id.clone(), stamp_of(&img.header));
        let cloud = match lock(&self.slam).as_mut() {
            Some(slam) => slam.handle_depth_image(to_image_frame(img), &tf_lookup(&self.tf)),
            None => return,
        };
        if let Some(cloud) = cloud {
            self.depth_cloud
                .publish(&to_point_cloud2(&cloud))
                .await
                .ok();
        }
        self.publish(&frame_id, stamp_ns).await;
    }

    async fn handle_depth_camera_info(&mut self, info: CameraInfo) {
        if !self.cameras_on(&info.header.frame_id) {
            return;
        }
        if let Some(slam) = lock(&self.slam).as_mut() {
            slam.handle_depth_camera_info(to_camera_model(info));
        }
    }

    /// With no camera_mode a camera's messages are dropped, with a warning per frame.
    fn cameras_on(&self, frame_id: &str) -> bool {
        if !self.config.camera_mode.is_empty() {
            return true;
        }
        dim_slam::warn_throttled!(
            key = (frame_id,);
            frame = %frame_id,
            "camera message dropped: camera_mode is not set, so no camera is tracked",
        );
        false
    }

    async fn handle_lidar(&mut self, msg: PointCloud2) {
        let stamp_ns = stamp_of(&msg.header);
        if self.behind_on(&msg.header.frame_id, stamp_ns) {
            return;
        }
        let Some(scan) = to_lidar_scan(&msg) else {
            tracing::warn!(frame = %msg.header.frame_id, "cloud dropped: no little-endian float32 x/y/z");
            return;
        };
        let (start, age) = (std::time::Instant::now(), age_s(scan.timestamp_ns));
        self.take_opened_body_usds();
        self.refresh_body();
        if self.unplaced_body.is_some() {
            self.place_body();
        }
        // a sweep before the body mask is placed would map the robot's own returns
        if self.config.body_mask.enabled && !self.body_placed {
            self.unmasked_scans_dropped += 1;
            return;
        }
        let early = match lock(&self.slam).as_mut() {
            Some(slam) => {
                slam.push_cloud(&scan, &tf_lookup(&self.tf));
                // timed tf already covers the sweep's end, so its deskewed cloud goes before the filter matches it
                (self.config.publish_freq_sec > 0.0).then(|| slam.take_deskewed())
            }
            None => return,
        };
        let mut took = start.elapsed().as_secs_f64();
        if let Some(clouds) = early {
            self.publish_deskewed(clouds).await;
        }
        let fusing = std::time::Instant::now();
        if let Some(slam) = lock(&self.slam).as_mut() {
            slam.fuse();
        }
        took += fusing.elapsed().as_secs_f64();
        let stats = &mut self.stats;
        stats.scans += 1;
        stats.scan_s += took;
        stats.scan_max_s = stats.scan_max_s.max(took);
        stats.scan_age_s += age;
        stats.scan_ages.push(age);
        if self.config.stats_every_scans > 0 && stats.scans >= self.config.stats_every_scans {
            self.log_stats();
        }
        self.publish(&msg.header.frame_id, stamp_ns).await;
    }

    /// Skips (warning) a sweep whose lidar's next sweep is already out: keeping up beats queueing; IMU is never skipped.
    fn behind_on(&mut self, frame_id: &str, stamp_ns: i64) -> bool {
        let age = age_s(stamp_ns);
        let window = self.config.recent_window;
        let clock = self.sweep_clock.entry(frame_id.to_string()).or_default();
        let Some((usual_age, period_s)) = clock.record(stamp_ns, age, window) else {
            return false;
        };
        // a sweep a whole period older than this lidar's usual latency: its next sweep is already out
        if age <= usual_age + period_s {
            return false;
        }
        self.stale_sweeps_skipped += 1;
        dim_slam::warn_throttled!(
            frame = %frame_id,
            age_s = age,
            usual_age_s = usual_age,
            sweep_s = period_s,
            skipped = self.stale_sweeps_skipped,
            "dim_slam is behind: sweep skipped, a newer one of this lidar is already out",
        );
        true
    }

    async fn handle_imu(&mut self, msg: Imu) {
        let sample = to_imu_sample(&msg);
        let (start, age) = (std::time::Instant::now(), age_s(sample.timestamp_ns));
        match lock(&self.slam).as_mut() {
            Some(slam) => slam.handle_imu(&sample, &tf_lookup(&self.tf)),
            None => return,
        }
        self.stats.imus += 1;
        self.stats.imu_s += start.elapsed().as_secs_f64();
        self.stats.imu_age_s += age;
        self.publish(&msg.header.frame_id, sample.timestamp_ns)
            .await;
    }

    async fn handle_odom_sources(&mut self, msg: Odometry) {
        let estimate = to_estimate(&msg);
        match lock(&self.slam).as_mut() {
            Some(slam) => slam.handle_source(&estimate, &tf_lookup(&self.tf)),
            None => return,
        }
        self.publish(&msg.header.frame_id, estimate.timestamp_ns)
            .await;
    }

    /// After a message: the estimate at its stamp if its frame is the one to publish with, then the deskewed clouds (so their tf is already out).
    async fn publish(&mut self, frame_id: &str, stamp_ns: i64) {
        let publishing = if self.config.publish_freq_sec > 0.0 {
            false
        } else if self.config.publish_with.is_empty() {
            self.frame_rates.record(frame_id, self.config.recent_window)
        } else {
            self.config.publish_with == frame_id
        };
        let (deskewed_clouds, pose) = {
            let mut guard = lock(&self.slam);
            let Some(slam) = guard.as_mut() else {
                return;
            };
            // fused poses still go: only as the estimate at a message's stamp
            slam.take_published();
            if self.config.publish_freq_sec > 0.0 && slam.newest_state() != self.locator_at {
                self.locator_at = slam.newest_state();
                *lock_locator(&self.locator) = Some(slam.locator());
            }
            let pose = if publishing {
                slam.location_at(stamp_ns)
            } else {
                None
            };
            (slam.take_deskewed(), pose)
        };
        if let Some(estimate) = pose {
            let every = self.config.stats_every_scans as usize;
            if every > 0 {
                self.stats.pose_ages.push(age_s(estimate.timestamp_ns));
                // a camera-only run has no scans to report on: its poses report as often
                if self.stats.pose_ages.len() >= every && self.stats.scans == 0 {
                    self.log_stats();
                }
            }
            publish_pose(&self.odometry, &self.tf, self.config.publish_tf, &estimate).await;
        }
        self.publish_deskewed(deskewed_clouds).await;
    }

    /// Publishes deskewed clouds, unless the body they should be cut by is not placed yet.
    async fn publish_deskewed(&mut self, deskewed_clouds: Vec<dim_slam::DeskewedCloud>) {
        let masking = self.config.body_mask.enabled;
        for deskewed in deskewed_clouds {
            if masking && !self.body_placed {
                self.unmasked_scans_dropped += 1;
                continue;
            }
            let msg = to_deskewed_cloud_msg(&deskewed);
            let msg = if deskewed.labels.is_empty() {
                msg
            } else {
                match with_label_field(msg, &self.label_names, &deskewed.labels) {
                    Ok(labeled) => labeled,
                    Err(error) => {
                        dim_slam::warn_throttled!(%error, "deskewed cloud not published: its body labels did not fit");
                        continue;
                    }
                }
            };
            if let Err(error) = self.deskewed_cloud.publish(&msg).await {
                dim_slam::warn_throttled!(%error, "deskewed cloud not published");
            }
        }
    }

    fn log_stats(&mut self) {
        let mut stats = std::mem::take(&mut self.stats);
        let (scans, imus) = (stats.scans as f64, stats.imus.max(1) as f64);
        let (scan_ages, pose_ages) = (&mut stats.scan_ages, &mut stats.pose_ages);
        tracing::info!(
            scans = stats.scans,
            scan_ms_mean = 1e3 * stats.scan_s / scans,
            scan_ms_max = 1e3 * stats.scan_max_s,
            scan_age_ms_mean = 1e3 * stats.scan_age_s / scans,
            imus = stats.imus,
            imu_ms_mean = 1e3 * stats.imu_s / imus,
            imu_age_ms_mean = 1e3 * stats.imu_age_s / imus,
            scan_age_ms_p50 = quantile_ms(scan_ages, 0.5),
            scan_age_ms_p95 = quantile_ms(scan_ages, 0.95),
            scan_age_ms_max = quantile_ms(scan_ages, 1.0),
            poses_published = pose_ages.len(),
            pose_age_ms_p50 = quantile_ms(pose_ages, 0.5),
            pose_age_ms_p95 = quantile_ms(pose_ages, 0.95),
            pose_age_ms_max = quantile_ms(pose_ages, 1.0),
            "input stats"
        );
        let shared = self.slam.clone();
        let guard = lock(&shared);
        if let Some(slam) = guard.as_ref() {
            let mask = slam.body_mask_stats();
            if mask.scans + mask.unposed > 0
                || self.unplaced_body.is_some()
                || self.unmasked_scans_dropped > 0
            {
                tracing::info!(
                    cut_scans = mask.scans,
                    dropped_unposed_scans = mask.unposed,
                    points_in = mask.points_in,
                    points_on_body = mask.points_on_body,
                    dropped_before_body = self.unmasked_scans_dropped,
                    filter_points_cut = mask.filter_points_cut,
                    filter_scans_unposed = mask.filter_scans_unposed,
                    stale_sweeps_skipped = self.stale_sweeps_skipped,
                    waiting = ?self.body_usds.as_ref().map(|body| body.usds.waiting()),
                    unplaced = self.unplaced_body.is_some(),
                    "body mask stats"
                );
            }
            slam.report();
        }
    }

    async fn report(&mut self) {
        if let Some(slam) = lock(&self.slam).as_ref() {
            slam.report();
        }
    }
}

/// One lidar's sweep period (median stamp gap, so one short gap can't shrink it) and usual latency (lowest age), over its last `window` sweeps.
#[derive(Default)]
struct SweepClock {
    last_ns: Option<i64>,
    gaps: std::collections::VecDeque<f64>,
    ages: std::collections::VecDeque<f64>,
}

impl SweepClock {
    /// Records a sweep (stamp, age on arrival); its lidar's usual age and sweep period once both are known.
    fn record(&mut self, stamp_ns: i64, age_s: f64, window: usize) -> Option<(f64, f64)> {
        if let Some(last_ns) = self.last_ns.filter(|last| stamp_ns > *last) {
            self.gaps.push_back((stamp_ns - last_ns) as f64 / 1e9);
            if self.gaps.len() > window {
                self.gaps.pop_front();
            }
        }
        self.last_ns = Some(self.last_ns.map_or(stamp_ns, |last| last.max(stamp_ns)));
        self.ages.push_back(age_s);
        if self.ages.len() > window {
            self.ages.pop_front();
        }
        let usual = self.ages.iter().copied().fold(f64::INFINITY, f64::min);
        let mut gaps: Vec<f64> = self.gaps.iter().copied().collect();
        gaps.sort_by(f64::total_cmp);
        let period_s = gaps.get(gaps.len() / 2).copied()?;
        (period_s > 0.0 && usual.is_finite()).then_some((usual, period_s))
    }
}

/// The frames of the last `window` input messages, and the frame that has the most of them.
#[derive(Default)]
struct FrameRates {
    recent: std::collections::VecDeque<String>,
    counts: std::collections::HashMap<String, usize>,
    busiest: String,
}

impl FrameRates {
    /// Records a message of `frame_id`; true when it is the busiest frame's (kept until another has strictly more).
    fn record(&mut self, frame_id: &str, window: usize) -> bool {
        self.recent.push_back(frame_id.to_string());
        *self.counts.entry(frame_id.to_string()).or_default() += 1;
        if self.recent.len() > window {
            if let Some(oldest) = self.recent.pop_front() {
                if let Some(count) = self.counts.get_mut(&oldest) {
                    *count = count.saturating_sub(1);
                    if *count == 0 {
                        self.counts.remove(&oldest);
                    }
                }
            }
        }
        let count_of = |frame: &str| self.counts.get(frame).copied().unwrap_or(0);
        if count_of(frame_id) > count_of(&self.busiest) {
            self.busiest = frame_id.to_string();
        }
        self.busiest == frame_id
    }
}

/// The estimator, shared by the handlers and the timed publisher.
type SharedSlam = std::sync::Arc<std::sync::Mutex<Option<DimSlamCore>>>;

/// The estimator, even after a holder panicked (its state is still the best there is).
fn lock_locator(locator: &SharedLocator) -> std::sync::MutexGuard<'_, Option<dim_slam::Locator>> {
    locator
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// The recent states the timed publisher reads, shared with the handlers that refresh them.
type SharedLocator = std::sync::Arc<std::sync::Mutex<Option<dim_slam::Locator>>>;

fn lock(slam: &SharedSlam) -> std::sync::MutexGuard<'_, Option<DimSlamCore>> {
    slam.lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// A message header's stamp, ns.
fn stamp_of(header: &dimos_module::lcm_msgs::std_msgs::Header) -> i64 {
    header.stamp.sec as i64 * 1_000_000_000 + header.stamp.nsec as i64
}

/// One pose on odometry, and on tf when publish_tf.
async fn publish_pose(
    odometry: &Output<Odometry>,
    tf: &Tf,
    publish_tf: bool,
    estimate: &dim_slam::OdometryEstimate,
) {
    if let Err(error) = odometry.publish(&to_odometry_msg(estimate)).await {
        dim_slam::warn_throttled!(%error, "odometry not published");
    }
    if publish_tf {
        if let Err(error) = tf.publish(&[to_transform(estimate)]).await {
            dim_slam::warn_throttled!(%error, "odometry transform not published");
        }
    }
}

/// Publishes the estimate at the wall clock's now every period_s, for as long as the module runs.
fn spawn_timed_publisher(
    locator: SharedLocator,
    odometry: Output<Odometry>,
    tf: Tf,
    publish_tf: bool,
    period_s: f64,
) {
    let period = match std::time::Duration::try_from_secs_f64(period_s) {
        Ok(period) if !period.is_zero() => period,
        _ => {
            tracing::error!(
                period_s,
                "publish_freq_sec is not a usable period; the timed publisher is off"
            );
            return;
        }
    };
    let mut ticks = tokio::time::interval(period);
    // a late tick is skipped, not made up in a burst
    ticks.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    tokio::spawn(async move {
        loop {
            ticks.tick().await;
            let now_ns = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map_or(0, |d| d.as_nanos() as i64);
            let estimate = lock_locator(&locator)
                .as_ref()
                .and_then(|locator| locator.location_at(now_ns));
            if let Some(estimate) = estimate {
                publish_pose(&odometry, &tf, publish_tf, &estimate).await;
            }
        }
    });
}

/// Pin the main thread (the filter's) alone to `cpus[0]`, every other thread (runtime, zenoh) to the rest.
#[cfg(target_os = "linux")]
fn pin_to(cpus: &[usize]) {
    if cpus.is_empty() {
        return;
    }
    // isolated cores are never balanced, so a shared set leaves every thread on one core
    let (filter_cpus, other_cpus) = match cpus.split_first() {
        Some((first, rest)) if !rest.is_empty() => (std::slice::from_ref(first), rest),
        _ => (cpus, cpus),
    };
    let cpu_set = |cpus: &[usize]| {
        // SAFETY: a zeroed cpu_set_t is the empty set and CPU_SET writes within it
        unsafe {
            let mut set: libc::cpu_set_t = std::mem::zeroed();
            for &cpu in cpus {
                libc::CPU_SET(cpu, &mut set);
            }
            set
        }
    };
    let (filter_set, other_set) = (cpu_set(filter_cpus), cpu_set(other_cpus));
    // SAFETY: getpid has no preconditions
    let main_tid = unsafe { libc::getpid() };
    let tids = std::fs::read_dir("/proc/self/task")
        .into_iter()
        .flatten()
        .flatten();
    let failed = tids
        .filter_map(|t| t.file_name().to_str()?.parse::<libc::pid_t>().ok())
        .filter(|&tid| {
            let set = if tid == main_tid {
                &filter_set
            } else {
                &other_set
            };
            // SAFETY: set is a valid cpu_set_t of the size passed
            unsafe {
                libc::sched_setaffinity(tid, std::mem::size_of::<libc::cpu_set_t>(), set) != 0
            }
        })
        .count();
    if failed == 0 {
        tracing::info!(?filter_cpus, ?other_cpus, "pinned");
    } else {
        tracing::warn!(?cpus, failed, error = %std::io::Error::last_os_error(), "could not pin every thread");
    }
}

#[cfg(not(target_os = "linux"))]
fn pin_to(cpus: &[usize]) {
    if !cpus.is_empty() {
        tracing::warn!(?cpus, "cpus is Linux-only; ignored");
    }
}

/// Seconds from a message's stamp to now on this host's clock (the stamps are the lidar's PTP clock).
fn age_s(stamp_ns: i64) -> f64 {
    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64());
    now - stamp_ns as f64 / 1e9
}

#[tokio::main]
async fn main() {
    run_with_transport::<DimSlam>().await;
}

#[cfg(test)]
mod tests {
    use super::{FrameRates, SweepClock};

    const WINDOW: usize = 128;

    #[test]
    fn a_sweep_is_behind_only_a_period_past_its_lidars_usual_latency() {
        let mut clock = SweepClock::default();
        // 0.1 s sweeps that always arrive 0.21 s after their stamp: slow transport, never behind
        let mut usual = None;
        for i in 0..20i64 {
            usual = clock.record(i * 100_000_000, 0.21, WINDOW);
        }
        let (usual_age, period_s) = usual.unwrap();
        assert!((usual_age - 0.21).abs() < 1e-9 && (period_s - 0.1).abs() < 1e-9);
        assert!(0.21 <= usual_age + period_s);
        // one arriving 0.35 s old: its next sweep is already out
        let (usual_age, period_s) = clock.record(20 * 100_000_000, 0.35, WINDOW).unwrap();
        assert!(0.35 > usual_age + period_s);
    }

    #[test]
    fn one_short_gap_does_not_shrink_the_sweep_period() {
        let mut clock = SweepClock::default();
        for sweep_index in 0..20i64 {
            clock.record(sweep_index * 100_000_000, 0.12, WINDOW);
        }
        // the same sweep again 4.8 ms later (the M20's rear Airy did this once, and every later sweep was skipped)
        clock.record(19 * 100_000_000 + 4_800_000, 0.12, WINDOW);
        let (usual_age, period_s) = clock.record(20 * 100_000_000, 0.15, WINDOW).unwrap();
        assert!((period_s - 0.1).abs() < 1e-9);
        assert!(0.15 <= usual_age + period_s);
    }

    #[test]
    fn the_frame_with_most_of_the_window_wins_and_old_messages_age_out() {
        let mut rates = FrameRates::default();
        // a full window of lidar, then imu outnumbers it as lidar's messages age out
        for _ in 0..WINDOW {
            assert!(rates.record("lidar", WINDOW));
        }
        let half = WINDOW / 2;
        for _ in 0..half {
            assert!(!rates.record("imu", WINDOW));
        }
        assert!(rates.record("imu", WINDOW));
        assert!(!rates.record("lidar", WINDOW));
        assert!(rates.recent.len() == WINDOW);
    }

    #[test]
    fn a_tie_keeps_the_frame_already_chosen() {
        let mut rates = FrameRates::default();
        assert!(rates.record("front", WINDOW));
        assert!(!rates.record("rear", WINDOW));
        for _ in 0..WINDOW {
            assert!(rates.record("front", WINDOW));
            assert!(!rates.record("rear", WINDOW));
        }
    }
}

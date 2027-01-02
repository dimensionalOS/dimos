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

//! Native PGO module: scans wait for tf to cover their stamp, get posed in the body frame, and a worker feeds GscPgo.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};

use dimos_gsc_pgo::closure_candidate::ClosureCandidate;
use dimos_gsc_pgo::gsc_pgo::CloudWithPose;
use dimos_gsc_pgo::location_constraint::LocationConstraint;
use dimos_gsc_pgo::mat3::{self, Mat3, Vec3};
use dimos_gsc_pgo::publish::extract_xyz;
use dimos_module::lcm_msgs::nav_msgs::Odometry;
use dimos_module::lcm_msgs::sensor_msgs::PointCloud2;
use dimos_module::lcm_msgs::std_msgs;
use dimos_module::{run_with_transport, Input, Module, Output, Tf};
use tokio::sync::Notify;
use tracing::{error, info, warn};

mod config;
mod graph_publisher;
mod tf_match;
mod worker;

use config::Config;
use tf_match::{match_scans_to_tf, push_waiting_scan};
use worker::Worker;

// ---- shared state ---------------------------------------------------------------

/// A scan waiting for tf to cover its stamp, its points still in its own frame.
struct WaitingScan {
    ts: f64,
    frame_id: String,
    points: dimos_gsc_pgo::pointcloud::PointCloud,
}

/// A landmark sighting in the body frame, waiting for the worker (a sighting id replaces that sighting's earlier one).
struct LandmarkFix {
    sighting: Option<u64>,
    ts: f64,
    landmark: u64,
    rotation: Mat3,
    position: Vec3,
    information: [[f64; 6]; 6],
    inlier_probability: f64,
}

/// A sensor's measured position in a fixed world frame, waiting for the worker (`GscPgo::add_coordinate_factor`).
struct WorldFix {
    ts: f64,
    frame: u32,
    lever: Vec3,
    position: Vec3,
    covariance: Mat3,
}

#[derive(Default)]
struct SharedState {
    /// World-position fixes not yet handed to the pose graph.
    world_fixes: Vec<WorldFix>,
    /// World frame names; index = frame id in the pose graph.
    world_frames: Vec<String>,
    /// Landmark sightings not yet handed to the pose graph, and landmark names (index = id).
    landmark_factors: Vec<LandmarkFix>,
    pub(crate) landmark_names: Vec<String>,
    /// Sighting ids (`constraint_instance_id`); index = id in the pose graph.
    sighting_names: Vec<String>,
    /// Closure candidates not yet handed to the pose graph.
    closure_candidates: Vec<ClosureCandidate>,
    /// Reject out-of-order scans.
    last_scan_time: f64,
    /// Scans waiting for tf, oldest first.
    waiting_scans: VecDeque<WaitingScan>,
    /// Posed body-frame scans waiting for the worker.
    cloud_buffer: VecDeque<CloudWithPose>,
    /// A background solve (or, in fast mode, a closure-search job or zip) finished and waits to land.
    work_finished: bool,
    /// A render asked for the whole pose graph and it hasn't been sent yet.
    pose_graph_requested: bool,
    /// The premap's place-recognition clouds are to go out (at startup, and per premap_request).
    premap_requested: bool,
}

type Shared<T> = Arc<Mutex<T>>;

/// `name`'s index in `names`, appended if new.
pub(crate) fn index_of(names: &mut Vec<String>, name: &str) -> usize {
    names
        .iter()
        .position(|existing_name| existing_name == name)
        .unwrap_or_else(|| {
            names.push(name.to_string());
            names.len() - 1
        })
}

// ---- module ----------------------------------------------------------------------

#[derive(Module)]
#[module(setup = spawn_worker, teardown = stop_worker)]
struct GscPgoModule {
    #[input(decode = PointCloud2::decode, handler = on_cloud)]
    cloud: Input<PointCloud2>,

    // World-frame position fix (GPS, mocap): frame_id = world frame, child_frame_id = sensor mount, xyz cov in m².
    #[input(decode = Odometry::decode, handler = on_coordinate_factor)]
    coordinate_factor: Input<Odometry>,

    // Landmark sighting: a repeated constraint_instance_id replaces its sighting; zero quaternion or variance = unknown.
    #[input(decode = LocationConstraint::decode, handler = on_landmark_factor)]
    landmark_factor: Input<LocationConstraint>,

    // a place-recognition source's match for a keyframe (the scan_context module), proposed from once its query is complete
    #[input(decode = ClosureCandidate::decode, handler = on_closure_candidate)]
    closure_candidate: Input<ClosureCandidate>,

    // any message asks for the premap's place-recognition clouds again (a place-recognition source that started late)
    #[input(decode = std_msgs::Bool::decode, handler = on_premap_request)]
    premap_request: Input<std_msgs::Bool>,

    // any message asks for one pose_graph publish (for rendering); pose_graph is not sent otherwise
    #[input(decode = std_msgs::Bool::decode, handler = on_pose_graph_request)]
    pose_graph_request: Input<std_msgs::Bool>,

    #[output(encode = Odometry::encode)]
    corrected_odometry: Output<Odometry>,

    #[tf]
    tf: Tf,

    // every keyframe at its current pose, once per pose_graph_request
    #[output(encode = PointCloud2::encode)]
    pose_graph: Output<PointCloud2>,

    // once per keyframe: its raw odometry pose and the box around every scan since the previous keyframe
    #[output(encode = PointCloud2::encode)]
    new_keyframe: Output<PointCloud2>,

    // once per keyframe: its cloud in the body frame as it arrived (stamped with the keyframe's time), for place recognition
    #[output(encode = PointCloud2::encode)]
    keyframe_cloud: Output<PointCloud2>,

    // at startup and per premap_request: how many premap_keyframe_cloud messages follow (0 = no premap)
    #[output(encode = std_msgs::Int32::encode)]
    premap_keyframe_count: Output<std_msgs::Int32>,

    // then each premap keyframe's place-recognition cloud in the body frame, stamped with its time (no points = no cloud)
    #[output(encode = PointCloud2::encode)]
    premap_keyframe_cloud: Output<PointCloud2>,

    // the loop-overlap pressure when it changes; place recognition walks top_k / (1 - pressure) look-alikes deep
    #[output(encode = std_msgs::Float32::encode)]
    pressure: Output<std_msgs::Float32>,

    // per keyframe when a solve moved any: its pose before, the delta, the event's version and closed_with
    #[output(encode = PointCloud2::encode)]
    loop_closure_event: Output<PointCloud2>,

    // closure candidate lifecycle events with both keyframes' positions, for drawing closure edges
    #[output(encode = PointCloud2::encode)]
    closure_edges: Output<PointCloud2>,

    // JSON lines tagged "kind" (pressure, closure, keyframe, solve, odometry_drift, timing) and "ts"
    #[output(encode = std_msgs::String::encode)]
    debug_log: Output<std_msgs::String>,

    #[config]
    config: Config,

    state: Shared<SharedState>,
    /// Signaled by callbacks when new work is enqueued.
    wake: Arc<Condvar>,
    /// Signaled when a scan joins `waiting_scans`.
    scan_arrived: Arc<Notify>,
    worker: Option<WorkerHandle>,
}

struct WorkerHandle {
    stop: Arc<AtomicBool>,
    thread: std::thread::JoinHandle<()>,
    tf_matcher: tokio::task::JoinHandle<()>,
}

impl GscPgoModule {
    async fn spawn_worker(&mut self) {
        // a bad setting stops startup here, not in the worker after the module reported ready
        if let Err(error) = self.config.pgo().validate() {
            panic!("gsc_pgo config: {error}");
        }
        // the premap's clouds go out once at startup; a source that subscribed later asks again (premap_request)
        self.state.lock().expect("state").premap_requested = true;
        let stop = Arc::new(AtomicBool::new(false));
        let worker = Worker {
            state: Arc::clone(&self.state),
            config: self.config.clone(),
            corrected_odometry: self.corrected_odometry.clone(),
            pose_graph: self.pose_graph.clone(),
            new_keyframe: self.new_keyframe.clone(),
            keyframe_cloud: self.keyframe_cloud.clone(),
            premap_keyframe_count: self.premap_keyframe_count.clone(),
            premap_keyframe_cloud: self.premap_keyframe_cloud.clone(),
            pressure: self.pressure.clone(),
            loop_closure_event: self.loop_closure_event.clone(),
            closure_edges: self.closure_edges.clone(),
            debug_log: self.debug_log.clone(),
            tf: self.tf.clone(),
            rt: tokio::runtime::Handle::current(),
            stop: Arc::clone(&stop),
            wake: Arc::clone(&self.wake),
        };
        let thread = std::thread::Builder::new()
            .name("gsc-pgo-worker".into())
            .spawn(move || worker.run())
            .expect("spawn PGO worker thread");
        let tf_matcher = tokio::spawn(match_scans_to_tf(
            self.tf.clone(),
            Arc::clone(&self.state),
            Arc::clone(&self.scan_arrived),
            Arc::clone(&self.wake),
            self.config.clone(),
        ));
        self.worker = Some(WorkerHandle {
            stop,
            thread,
            tf_matcher,
        });
        info!("PGO native module started");
    }

    async fn stop_worker(&mut self) {
        if let Some(WorkerHandle {
            stop,
            thread,
            tf_matcher,
        }) = self.worker.take()
        {
            tf_matcher.abort();
            // under the state lock, so the worker's idle check cannot miss it
            let guard = self.state.lock().expect("state");
            stop.store(true, Ordering::Relaxed);
            drop(guard);
            self.wake.notify_all();
            match tokio::task::spawn_blocking(move || thread.join()).await {
                Ok(Ok(())) => {}
                Ok(Err(_)) => error!("PGO worker thread panicked"),
                Err(error) => error!(error = %error, "joining the PGO worker thread failed"),
            }
        }
    }

    async fn on_closure_candidate(&mut self, msg: ClosureCandidate) {
        self.state
            .lock()
            .expect("state")
            .closure_candidates
            .push(msg);
        self.wake.notify_one();
    }

    async fn on_premap_request(&mut self, _msg: std_msgs::Bool) {
        self.state.lock().expect("state").premap_requested = true;
        self.wake.notify_one();
    }

    async fn on_pose_graph_request(&mut self, _msg: std_msgs::Bool) {
        self.state.lock().expect("state").pose_graph_requested = true;
        self.wake.notify_one();
    }

    async fn on_coordinate_factor(&mut self, msg: Odometry) {
        let ts = msg.header.stamp.sec as f64 + msg.header.stamp.nsec as f64 / 1e9;
        let mount = &msg.child_frame_id;
        let body = &self.config.body_frame;
        let lever = if mount.is_empty() || mount == body {
            [0.0; 3]
        } else {
            // no mount tf: drop rather than bias the map
            let Some(transform) = self.tf.lookup(body, mount).at(ts).get() else {
                return;
            };
            let translation = transform.translation();
            [translation.x, translation.y, translation.z]
        };
        let pose_covariance = &msg.pose.covariance;
        let covariance = [
            [pose_covariance[0], pose_covariance[1], pose_covariance[2]],
            [pose_covariance[6], pose_covariance[7], pose_covariance[8]],
            [
                pose_covariance[12],
                pose_covariance[13],
                pose_covariance[14],
            ],
        ];
        let pose_position = &msg.pose.pose.position;
        let position = [pose_position.x, pose_position.y, pose_position.z];
        if !position
            .iter()
            .chain(covariance.iter().flatten())
            .all(|value| value.is_finite())
        {
            warn!(frame = %msg.header.frame_id, "world position not finite; dropped");
            return;
        }
        let mut state = self.state.lock().expect("state");
        let frame = index_of(&mut state.world_frames, &msg.header.frame_id) as u32;
        state.world_fixes.push(WorldFix {
            ts,
            frame,
            lever,
            position,
            covariance,
        });
        drop(state);
        self.wake.notify_one();
    }

    async fn on_landmark_factor(&mut self, msg: LocationConstraint) {
        let ts = msg.ts;
        let sensor = &msg.frame_id;
        let body = &self.config.body_frame;
        let sighting_position = msg.position;
        let [qx, qy, qz, qw] = msg.orientation_xyzw;
        let sighting_covariance = &msg.covariance;
        // the covariance is already (rotation, position), as the pose graph wants its information, zero where unknown
        let mut information: [[f64; 6]; 6] =
            dimos_gsc_pgo::solve::landmarks::known_inverse(&std::array::from_fn(|row| {
                std::array::from_fn(|col| sighting_covariance[6 * row + col])
            }));
        let norm = (qw * qw + qx * qx + qy * qy + qz * qz).sqrt();
        let seen: Mat3 = if norm > 0.0 {
            mat3::rotation_from_quat(&[qw, qx, qy, qz])
        } else {
            for (row_index, row) in information.iter_mut().enumerate() {
                for (col_index, value) in row.iter_mut().enumerate() {
                    if row_index < 3 || col_index < 3 {
                        *value = 0.0;
                    }
                }
            }
            mat3::identity()
        };
        let mut mount = mat3::identity();
        let (mut rotation, mut position) = (seen, sighting_position);
        if !sensor.is_empty() && sensor != body {
            // no mount tf: drop rather than bias the map
            let Some(transform) = self.tf.lookup(body, sensor).at(ts).get() else {
                return;
            };
            let rotation_matrix = transform.rotation().to_rotation_matrix();
            mount =
                std::array::from_fn(|row| std::array::from_fn(|col| rotation_matrix[(row, col)]));
            let translation = transform.translation();
            rotation = mat3::mat_mul(&mount, &seen);
            position = mat3::add(
                &mat3::mat_vec(&mount, &position),
                &[translation.x, translation.y, translation.z],
            );
        }
        // the residual in the pose graph's terms is A times the message's, A = diag(seen^T, mount), so I <- A I A^T
        let seen_t = mat3::transpose(&seen);
        let to_graph_terms = |new_component: usize, old_component: usize| match (
            new_component < 3,
            old_component < 3,
        ) {
            (true, true) => seen_t[new_component][old_component],
            (false, false) => mount[new_component - 3][old_component - 3],
            _ => 0.0,
        };
        let information: [[f64; 6]; 6] = std::array::from_fn(|row| {
            std::array::from_fn(|col| {
                (0..6)
                    .flat_map(|old_row| (0..6).map(move |old_col| (old_row, old_col)))
                    .map(|(old_row, old_col)| {
                        to_graph_terms(row, old_row)
                            * information[old_row][old_col]
                            * to_graph_terms(col, old_col)
                    })
                    .sum()
            })
        });
        if !position
            .iter()
            .chain(rotation.iter().flatten())
            .chain(information.iter().flatten())
            .all(|value| value.is_finite())
        {
            warn!(landmark = %msg.to_id, "landmark sighting not finite; dropped");
            return;
        }
        let mut state = self.state.lock().expect("state");
        let landmark = index_of(&mut state.landmark_names, &msg.to_id) as u64;
        let sighting = (!msg.constraint_instance_id.is_empty())
            .then(|| index_of(&mut state.sighting_names, &msg.constraint_instance_id) as u64);
        state.landmark_factors.push(LandmarkFix {
            sighting,
            ts,
            landmark,
            rotation,
            position,
            information,
            inlier_probability: msg.inlier_probability,
        });
        drop(state);
        self.wake.notify_one();
    }

    /// Queue a scan until tf covers its stamp (`match_scans_to_tf`).
    async fn on_cloud(&mut self, msg: PointCloud2) {
        let ts = msg.header.stamp.sec as f64 + msg.header.stamp.nsec as f64 / 1e9;
        let points = match extract_xyz(&msg) {
            Ok(points) => points,
            Err(error) => {
                error!(error = %error, "lidar PointCloud2 parse failed; dropped");
                return;
            }
        };
        let mut state = self.state.lock().expect("state");
        if !push_waiting_scan(
            &mut state,
            WaitingScan {
                ts,
                frame_id: msg.header.frame_id,
                points,
            },
            self.config.max_scan_queue,
        ) {
            return;
        }
        drop(state);
        self.scan_arrived.notify_one();
    }
}

#[tokio::main]
async fn main() {
    run_with_transport::<GscPgoModule>().await;
}

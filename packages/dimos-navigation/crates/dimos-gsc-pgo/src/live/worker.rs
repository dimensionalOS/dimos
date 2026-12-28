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

//! The PGO worker thread: feeds posed scans to GscPgo oldest-first and publishes corrected odometry, tf, graph and logs.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar};

use dimos_gsc_pgo::gsc_pgo::{GscPgo, PoseWithTime};
use dimos_gsc_pgo::mat3::{self, Mat3, Vec3};
use dimos_gsc_pgo::publish::{build_closure_edge_records, build_odometry, build_xyz_cloud};
use dimos_module::lcm_msgs::nav_msgs::Odometry;
use dimos_module::lcm_msgs::sensor_msgs::PointCloud2;
use dimos_module::lcm_msgs::std_msgs;
use dimos_module::nalgebra::{Isometry3, Matrix3, Rotation3, Translation3, UnitQuaternion};
use dimos_module::{Output, Tf, Transform};
use tracing::{error, warn};

use crate::config::Config;
use crate::graph_publisher::GraphPublisher;
use crate::{Shared, SharedState};

pub(crate) struct Worker {
    pub(crate) state: Shared<SharedState>,
    pub(crate) config: Config,
    pub(crate) corrected_odometry: Output<Odometry>,
    pub(crate) tf: Tf,
    pub(crate) pose_graph: Output<PointCloud2>,
    pub(crate) new_keyframe: Output<PointCloud2>,
    pub(crate) keyframe_cloud: Output<PointCloud2>,
    pub(crate) premap_keyframe_count: Output<std_msgs::Int32>,
    pub(crate) premap_keyframe_cloud: Output<PointCloud2>,
    pub(crate) pressure: Output<std_msgs::Float32>,
    pub(crate) loop_closure_event: Output<PointCloud2>,
    pub(crate) closure_edges: Output<PointCloud2>,
    pub(crate) debug_log: Output<std_msgs::String>,
    pub(crate) rt: tokio::runtime::Handle,
    pub(crate) stop: Arc<AtomicBool>,
    pub(crate) wake: Arc<Condvar>,
}

impl Worker {
    fn publish<T>(&self, out: &Output<T>, msg: &T, what: &str) {
        if let Err(error) = self.rt.block_on(out.publish(msg)) {
            error!(error = %error, "{what} failed to publish");
        }
    }

    /// The premap's keyframe count, then each keyframe's place-recognition cloud (body frame, stamped with its time).
    fn publish_premap(&self, pgo: &GscPgo, body_frame: &str) {
        let clouds = pgo.premap_place_recognition_clouds();
        let count = std_msgs::Int32 {
            data: clouds.len() as i32,
        };
        self.publish(&self.premap_keyframe_count, &count, "premap_keyframe_count");
        for (time, cloud) in &clouds {
            let stamp = std::time::Duration::from_secs_f64(time.max(0.0));
            let points = cloud
                .as_deref()
                .map_or(&[][..], |loaded_cloud| &loaded_cloud[..]);
            let msg = build_xyz_cloud(
                points,
                stamp.as_secs() as i32,
                stamp.subsec_nanos(),
                body_frame,
            );
            self.publish(&self.premap_keyframe_cloud, &msg, "premap_keyframe_cloud");
        }
    }

    pub(crate) fn run(self) {
        if let Err(error) = rayon::ThreadPoolBuilder::new()
            .num_threads(self.config.worker_threads)
            .thread_name(|index| format!("gsc-worker-{index}"))
            .build_global()
        {
            warn!(error = %error, "could not cap the worker threads");
        }
        let mut pgo = GscPgo::new(self.config.pgo());
        // a prior map to relocalize against; its landmarks numbered as the landmark_factor input numbers live sightings
        if !self.config.premap_file.is_empty() {
            let mut landmark_id = |to_id: &str| {
                crate::index_of(&mut self.state.lock().expect("state").landmark_names, to_id) as u64
            };
            match dimos_gsc_pgo::relocalization::load::load_premap(
                std::path::Path::new(&self.config.premap_file),
                &self.config.premap_name,
                &self.config.body_frame,
                &mut landmark_id,
            ) {
                Ok(premap) => {
                    tracing::info!(
                        keyframes = premap.keyframes.len(),
                        map = %premap.name,
                        "premap loaded; relocalizing against it"
                    );
                    pgo.load_premap(premap);
                }
                Err(error) => error!(error = %error, "premap not loaded; running without it"),
            }
        }
        let (state, wake) = (Arc::clone(&self.state), Arc::clone(&self.wake));
        pgo.notify_when_solved(move || {
            state.lock().expect("state").work_finished = true;
            wake.notify_one();
        });
        let frame_id = self.config.map_frame.clone();
        let odom_frame = self.config.odom_frame.clone();
        let body_frame = self.config.body_frame.clone();
        // identity until the first correction, so map -> odom resolves from the start
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0.0, |duration| duration.as_secs_f64());
        self.publish_tf(&mat3::identity(), &[0.0; 3], now, &frame_id, &odom_frame);

        let publisher = GraphPublisher::spawn(&self, frame_id.clone());
        // progress already sent on debug_log / closure_edges
        let mut pressure_sent = 0usize;
        let mut closures_logged = 0usize;
        let mut timings_logged = 0usize;
        let mut edges_sent = 0usize;
        // the newest scan's stamp, the shortest gap between scans and the count: shutdown sends one shortest gap after the newest
        let (mut newest_scan_time, mut shortest_scan_gap, mut scans_posed) =
            (0.0f64, f64::INFINITY, 0usize);

        while !self.stop.load(Ordering::Relaxed) {
            // finished work moves on even without scans: a solve is adopted, a match or verification lands, a zip starts or lands
            let work_finished =
                std::mem::take(&mut self.state.lock().expect("state").work_finished);
            if work_finished && pgo.step_finished_work() {
                let last_time = pgo.key_poses().last().map_or(0.0, |kp| kp.time);
                publisher.send(&pgo, false, last_time);
                self.log_solve(&pgo, last_time);
            }
            // fixes and sightings join as they arrive; one alone starts a solve
            let (fixes, sightings) = {
                let mut state = self.state.lock().expect("state");
                (
                    std::mem::take(&mut state.world_fixes),
                    std::mem::take(&mut state.landmark_factors),
                )
            };
            if !fixes.is_empty() || !sightings.is_empty() {
                for fix in fixes {
                    pgo.add_coordinate_factor(
                        fix.ts,
                        fix.frame,
                        fix.lever,
                        fix.position,
                        fix.covariance,
                    );
                }
                for landmark_fix in sightings {
                    match landmark_fix.sighting {
                        Some(sighting) => pgo.replace_landmark_factor(
                            sighting,
                            (
                                landmark_fix.ts,
                                landmark_fix.landmark,
                                landmark_fix.rotation,
                                landmark_fix.position,
                                landmark_fix.information,
                                landmark_fix.inlier_probability,
                            ),
                        ),
                        None => pgo.add_landmark_factor(
                            landmark_fix.ts,
                            landmark_fix.landmark,
                            landmark_fix.rotation,
                            landmark_fix.position,
                            landmark_fix.information,
                            landmark_fix.inlier_probability,
                        ),
                    }
                }
                if pgo.update() {
                    let last_time = pgo.key_poses().last().map_or(0.0, |kp| kp.time);
                    publisher.send(&pgo, false, last_time);
                    self.log_solve(&pgo, last_time);
                }
            }
            // closure candidates are proposed from as soon as their query is complete, not at the next keyframe
            let candidates =
                std::mem::take(&mut self.state.lock().expect("state").closure_candidates);
            if !candidates.is_empty() {
                for candidate in candidates {
                    pgo.add_closure_candidate(candidate);
                }
                pgo.step_closure_candidates();
            }
            if std::mem::take(&mut self.state.lock().expect("state").premap_requested) {
                self.publish_premap(&pgo, &body_frame);
            }
            if std::mem::take(&mut self.state.lock().expect("state").pose_graph_requested) {
                let last_time = pgo.key_poses().last().map_or(0.0, |kp| kp.time);
                publisher.send(&pgo, true, last_time);
            }
            self.publish_closure_edges(&pgo, &mut edges_sent, &frame_id);
            self.log_closures(&pgo, &mut closures_logged);
            self.log_timings(&pgo, &mut timings_logged);
            let cloud_with_pose = {
                let mut state = self.state.lock().expect("state");
                state.cloud_buffer.pop_front()
            };
            let Some(cloud_with_pose) = cloud_with_pose else {
                // idle: re-check under the lock (stop is set under it too) so no wakeup is lost, then wait
                let state = self.state.lock().expect("state");
                if !self.stop.load(Ordering::Relaxed)
                    && state.cloud_buffer.is_empty()
                    && !state.work_finished
                    && state.world_fixes.is_empty()
                    && state.landmark_factors.is_empty()
                    && state.closure_candidates.is_empty()
                    && !state.pose_graph_requested
                    && !state.premap_requested
                {
                    drop(self.wake.wait(state).expect("state"));
                }
                continue;
            };

            let cur_time = cloud_with_pose.pose.second;
            if scans_posed > 0 && cur_time > newest_scan_time {
                shortest_scan_gap = shortest_scan_gap.min(cur_time - newest_scan_time);
            }
            newest_scan_time = newest_scan_time.max(cur_time);
            scans_posed += 1;

            let keyframe = pgo.add_key_pose(&cloud_with_pose);
            if let Some((scan, overlap)) = pgo.pressure() {
                if scan != pressure_sent {
                    pressure_sent = scan;
                    // what a place-recognition module sizes its look-alike walks by
                    let pressure = std_msgs::Float32 {
                        data: overlap.unresolved_loop_probability as f32,
                    };
                    self.publish(&self.pressure, &pressure, "pressure");
                    self.log(
                        "pressure",
                        cur_time,
                        serde_json::to_value(overlap).unwrap_or_default(),
                    );
                }
            }
            // a correction landing on a non-keyframe scan goes out with its graph before scans carry it; so does a fix or sighting this scan reached
            if !keyframe
                && (pgo.adopted_since_update() || pgo.waiting_measurement_ready())
                && pgo.update()
            {
                publisher.send(&pgo, true, cur_time);
                self.log_solve(&pgo, cur_time);
            }
            if !keyframe {
                self.publish_corrected(
                    &pgo,
                    &cloud_with_pose.pose,
                    cur_time,
                    &frame_id,
                    &body_frame,
                    &odom_frame,
                );
                continue;
            }

            if let Some(cloud) = pgo.newest_keyframe_cloud() {
                let pose = &cloud_with_pose.pose;
                let msg = build_xyz_cloud(cloud, pose.sec, pose.nsec, &body_frame);
                self.publish(&self.keyframe_cloud, &msg, "keyframe_cloud");
            }
            pgo.step_closure_search(false);
            let moved = pgo.update();
            publisher.send(&pgo, false, cur_time);
            if moved {
                self.log_solve(&pgo, cur_time);
            }

            self.publish_corrected(
                &pgo,
                &cloud_with_pose.pose,
                cur_time,
                &frame_id,
                &body_frame,
                &odom_frame,
            );

            let scan_queue = self.state.lock().expect("state").cloud_buffer.len();
            self.log(
                "keyframe",
                cur_time,
                serde_json::json!({
                    "keyframes": pgo.key_poses().len(),
                    "scan_queue": scan_queue,
                    "closure_search_running": pgo.closure_search_running(),
                    "solve_running": pgo.solve_started().is_some(),
                    "stage_seconds": pgo.stage_seconds().iter().map(|(stage, seconds)| (stage.to_string(), *seconds)).collect::<std::collections::BTreeMap<_, _>>(),
                }),
            );
        }
        let finish_moved = pgo.finish();
        pgo.overshoot_report();
        // with no scan posed there is no graph, and a stamp from no scan would read as a clock reset
        if scans_posed > 0 {
            // everything sent at shutdown shares one stamp, the shortest gap between scans after the newest: tf keeps the first sample of a stamp (so a tie with the last scan's would hide a change shutdown made), and no outage is ever the shortest gap, so it stays inside every tf window; with one distinct scan stamp there is nothing shorter to step by, so it ties
            let scan_period = if shortest_scan_gap.is_finite() {
                shortest_scan_gap
            } else {
                0.0
            };
            let shutdown_time = (newest_scan_time + scan_period)
                .max(pgo.key_poses().last().map_or(0.0, |kp| kp.time));
            // shutdown can still move the graph (a landing solve or closure), so it goes out before the publisher stops
            if finish_moved {
                publisher.send(&pgo, true, shutdown_time);
                self.log_solve(&pgo, shutdown_time);
            }
            // the final graph's frames at its stamp: the map -> odometry correction and each premap edge
            self.publish_tf(
                &pgo.rotation_offset(),
                &pgo.translation_offset(),
                shutdown_time,
                &frame_id,
                &odom_frame,
            );
            for (parent, child, rotation, translation) in
                pgo.premap_transforms(&frame_id, &self.config.premap_world_frame)
            {
                self.publish_tf(&rotation, &translation, shutdown_time, &parent, &child);
            }
        }
        self.publish_closure_edges(&pgo, &mut edges_sent, &frame_id);
        self.log_odometry_drift(&pgo, newest_scan_time);
    }

    fn log(&self, kind: &str, ts: f64, mut fields: serde_json::Value) {
        fields["kind"] = kind.into();
        fields["ts"] = ts.into();
        let msg = std_msgs::String {
            data: fields.to_string(),
        };
        self.publish(&self.debug_log, &msg, "debug_log");
    }

    /// Log each new `ClosureCandidateDiag` as `kind` "closure".
    fn log_closures(&self, pgo: &GscPgo, logged: &mut usize) {
        for diag in &pgo.closure_diagnostics()[*logged..] {
            self.log(
                "closure",
                diag.source_time,
                serde_json::to_value(diag).unwrap_or_default(),
            );
        }
        *logged = pgo.closure_diagnostics().len();
    }

    /// Log each new landed job's timing as `kind` "timing", which `benchmark/fit_timing.py` refits the timing json from.
    fn log_timings(&self, pgo: &GscPgo, logged: &mut usize) {
        for record in &pgo.timing_records()[*logged..] {
            self.log("timing", record.data_time, record.to_json());
        }
        *logged = pgo.timing_records().len();
    }

    fn log_solve(&self, pgo: &GscPgo, ts: f64) {
        if pgo.learned_odometry_error_estimate_measured() {
            self.log_odometry_drift(pgo, ts);
        }
        let closures = pgo.committed_closures();
        let judged = closures
            .iter()
            .filter(|closure| !closure.gnc_weight.is_nan())
            .count();
        let kept = closures
            .iter()
            .filter(|closure| closure.gnc_weight > dimos_gsc_pgo::solve::gnc::KEPT_WEIGHT)
            .count();
        self.log(
            "solve",
            ts,
            serde_json::json!({
                "committed": closures.len(),
                "judged": judged,
                "kept": kept,
                "graph_error": pgo.graph_error(),
                "keyframes": pgo.key_poses().len(),
                // landmark ids index `landmark_factor` names
                "landmarks": pgo.landmarks().iter().map(|(id, _, position)| serde_json::json!([id, position])).collect::<Vec<_>>(),
                "world_alignment": pgo.world_alignment().iter().map(|(frame, yaw, translation)| serde_json::json!([frame, yaw, translation])).collect::<Vec<_>>(),
            }),
        );
    }

    /// If a loop is kept, log the measured odometry error estimate as next-run config (`kind` "odometry_drift").
    fn log_odometry_drift(&self, pgo: &GscPgo, ts: f64) {
        let kept = pgo
            .committed_closures()
            .iter()
            .filter(|closure| closure.gnc_weight > dimos_gsc_pgo::solve::gnc::KEPT_WEIGHT)
            .count();
        if kept > 0 {
            let (drift, measured) = pgo.odometry_error_estimate_for_next_run();
            let mut fields = serde_json::Map::new();
            // next run's robot_calibration: the measured odometry error estimate
            let mut table = serde_json::Map::new();
            for (component, source) in ["xy", "z", "yaw", "tilt"].iter().enumerate() {
                table.insert(format!("{source}_per_sqrt_m"), drift[component][0].into());
                table.insert(format!("{source}_per_sqrt_rad"), drift[component][1].into());
                fields.insert(format!("{source}_measured"), measured[component].into());
            }
            fields.insert(
                "robot_calibration".into(),
                serde_json::json!({ "odometry_error_estimate": table }),
            );
            // plus the suggested deterministic_config and each LET's measured/estimated ratio (diagnostics)
            if let Ok(suggested) = serde_json::to_value(pgo.suggested_deterministic_config()) {
                fields.insert("suggested_deterministic_config".into(), suggested);
            }
            let mut ratios = serde_json::Map::new();
            for (name, ratio, jobs, _) in pgo.runtime_profile() {
                ratios.insert(
                    name.into(),
                    serde_json::json!({ "measured_over_estimated_max": ratio, "jobs": jobs }),
                );
            }
            fields.insert("let_measured".into(), serde_json::Value::Object(ratios));
            self.log("odometry_drift", ts, serde_json::Value::Object(fields));
        }
    }

    fn publish_closure_edges(&self, pgo: &GscPgo, sent: &mut usize, frame_id: &str) {
        let events = pgo.closure_edge_events();
        if events.len() <= *sent {
            return;
        }
        let ts = pgo.key_poses().last().map_or(0.0, |kp| kp.time);
        let msg = build_closure_edge_records(&events[*sent..], pgo.key_poses(), ts, frame_id);
        self.publish(&self.closure_edges, &msg, "closure_edges");
        *sent = events.len();
    }

    fn publish_corrected(
        &self,
        pgo: &GscPgo,
        pose: &PoseWithTime,
        ts: f64,
        frame_id: &str,
        body_frame: &str,
        odom_frame: &str,
    ) {
        let corrected_rotation = mat3::mat_mul(&pgo.rotation_offset(), &pose.rotation);
        let corrected_translation = mat3::add(
            &mat3::mat_vec(&pgo.rotation_offset(), &pose.translation),
            &pgo.translation_offset(),
        );
        let corrected = build_odometry(
            &corrected_rotation,
            &corrected_translation,
            ts,
            frame_id,
            body_frame,
        );
        self.publish(&self.corrected_odometry, &corrected, "corrected_odometry");

        self.publish_tf(
            &pgo.rotation_offset(),
            &pgo.translation_offset(),
            ts,
            frame_id,
            odom_frame,
        );
        // a premap's tf (`premap_tf_mode`), with every correction, stamped as the scan
        for (parent, child, rotation, translation) in
            pgo.premap_transforms(frame_id, &self.config.premap_world_frame)
        {
            self.publish_tf(&rotation, &translation, ts, &parent, &child);
        }
    }

    /// The map -> odometry correction on tf.
    fn publish_tf(&self, rotation: &Mat3, translation: &Vec3, ts: f64, parent: &str, child: &str) {
        let iso = Isometry3::from_parts(
            Translation3::new(translation[0], translation[1], translation[2]),
            UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(
                Matrix3::from_fn(|row, col| rotation[row][col]),
            )),
        );
        if let Err(error) = self
            .rt
            .block_on(self.tf.publish(&[Transform::new(parent, child, ts, iso)]))
        {
            error!(error = %error, "tf failed to publish");
        }
    }
}

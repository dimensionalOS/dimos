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

//! Scans wait until tf covers their stamp, then are posed (odom -> body) and put in the body frame.

use std::sync::{Arc, Condvar};
use std::time::Duration;

use dimos_gsc_pgo::gsc_pgo::{CloudWithPose, PoseWithTime};
use dimos_module::nalgebra::{Isometry3, Translation3};
use dimos_module::{warn_throttled, Tf};
use tokio::sync::Notify;

use crate::config::Config;
use crate::{Shared, SharedState, WaitingScan};

// ---- tf matching -------------------------------------------------------------------

/// A tolerance wider than any tf buffer, so `at(ts ± ANY_TIME_S)` only asks which side of `ts` an edge has samples on.
const ANY_TIME_S: f64 = 1e9;
/// How long a scan's wait for tf goes before tf warns that it is still missing (the wait then carries on).
const TF_WAIT_WARN_S: u64 = 10;

/// The tf queries a scan needs: `parent -> child` from the sample nearest `ts`, or from the nearest sample within
/// `tolerance` of `ts`; and the stamp of the path's stalest newest sample (asked silently, as it misses while waiting).
trait TfLookup {
    fn newest(&self, parent: &str, child: &str) -> Option<f64>;
    fn transform(
        &self,
        parent: &str,
        child: &str,
        ts: f64,
        tolerance: Option<f64>,
    ) -> Option<Isometry3<f64>>;
}

impl TfLookup for Tf {
    fn newest(&self, parent: &str, child: &str) -> Option<f64> {
        self.get_latest(parent, child).map(|t| t.ts)
    }
    fn transform(
        &self,
        parent: &str,
        child: &str,
        ts: f64,
        tolerance: Option<f64>,
    ) -> Option<Isometry3<f64>> {
        let lookup = self.lookup(parent, child).at(ts);
        let lookup = match tolerance {
            Some(tolerance) => lookup.tolerance(tolerance),
            None => lookup,
        };
        lookup
            .get()
            .map(|t| Isometry3::from_parts(Translation3::from(t.translation()), t.rotation()))
    }
}

/// What tf says about a waiting scan.
enum ScanMatch {
    /// Some edge on a path has no sample at or after the scan yet.
    Wait,
    /// Every edge has later samples but none at or before the scan: the scan is older than the tf buffer.
    TooOld,
    /// Posed in `odom_frame` with its points in `body_frame`.
    Ready(CloudWithPose),
}

/// Pose a scan from tf (`odom_frame -> body_frame`) and put its points in `body_frame` (`body_frame -> frame_id`),
/// each from the samples nearest the scan's stamp once every edge has a sample on both sides of it.
fn match_scan(
    tf: &impl TfLookup,
    scan: &WaitingScan,
    odom_frame: &str,
    body_frame: &str,
) -> ScanMatch {
    let paths = [
        (odom_frame, body_frame),
        (body_frame, scan.frame_id.as_str()),
    ];
    let moving = paths.iter().filter(|(parent, child)| parent != child);
    if !moving.clone().all(|(parent, child)| {
        tf.newest(parent, child)
            .is_some_and(|newest| newest >= scan.ts)
    }) {
        return ScanMatch::Wait;
    }
    if !moving.into_iter().all(|(parent, child)| {
        tf.transform(parent, child, scan.ts - ANY_TIME_S, Some(ANY_TIME_S))
            .is_some()
    }) {
        return ScanMatch::TooOld;
    }
    let (Some(pose), Some(mount)) = (
        tf.transform(odom_frame, body_frame, scan.ts, None),
        tf.transform(body_frame, &scan.frame_id, scan.ts, None),
    ) else {
        return ScanMatch::Wait;
    };
    let mount = mount.cast::<f32>();
    let points = scan
        .points
        .iter()
        .map(|p| {
            let q = mount * dimos_module::nalgebra::Point3::new(p[0], p[1], p[2]);
            [q.x, q.y, q.z]
        })
        .collect();
    let r = pose.rotation.to_rotation_matrix();
    let t = pose.translation.vector;
    let mut pose = PoseWithTime::new(
        std::array::from_fn(|i| std::array::from_fn(|j| r[(i, j)])),
        [t.x, t.y, t.z],
    );
    let sec = scan.ts.floor();
    pose.set_time(sec as i32, ((scan.ts - sec) * 1e9) as u32);
    ScanMatch::Ready(CloudWithPose {
        cloud: Some(Arc::new(points)),
        pose,
    })
}

/// Hand waiting scans to the worker as tf covers them, oldest first; waits on a new scan or a tf change, never a timer.
pub(crate) async fn match_scans_to_tf(
    tf: Tf,
    state: Shared<SharedState>,
    scan_arrived: Arc<Notify>,
    wake: Arc<Condvar>,
    config: Config,
) {
    let (odom_frame, body_frame) = (config.odom_frame.as_str(), config.body_frame.as_str());
    loop {
        let head = state
            .lock()
            .expect("state")
            .waiting_scans
            .front()
            .map(|scan| (scan.ts, scan.frame_id.clone()));
        let Some((ts, frame_id)) = head else {
            scan_arrived.notified().await;
            continue;
        };
        let matched = {
            let state = state.lock().expect("state");
            match state.waiting_scans.front() {
                Some(scan) if scan.ts == ts => match_scan(&tf, scan, odom_frame, body_frame),
                _ => continue,
            }
        };
        match matched {
            ScanMatch::Wait => {
                let covered = async {
                    for (parent, child) in
                        [(odom_frame, body_frame), (body_frame, frame_id.as_str())]
                    {
                        tf.lookup(parent, child)
                            .at(ts + ANY_TIME_S)
                            .tolerance(ANY_TIME_S)
                            .within(Duration::from_secs(TF_WAIT_WARN_S))
                            .await;
                    }
                };
                tokio::select! {
                    _ = covered => {}
                    _ = scan_arrived.notified() => {}
                }
            }
            ScanMatch::TooOld => {
                warn_throttled!(
                    Duration::from_secs(TF_WAIT_WARN_S),
                    frame = %frame_id,
                    ts,
                    "scan is older than the tf buffer; dropped"
                );
                let mut state = state.lock().expect("state");
                if state
                    .waiting_scans
                    .front()
                    .is_some_and(|scan| scan.ts == ts)
                {
                    state.waiting_scans.pop_front();
                }
            }
            ScanMatch::Ready(cloud_with_pose) => {
                let mut state = state.lock().expect("state");
                if state
                    .waiting_scans
                    .front()
                    .is_some_and(|scan| scan.ts == ts)
                {
                    state.waiting_scans.pop_front();
                }
                state.cloud_buffer.push_back(cloud_with_pose);
                let cap = config.max_scan_queue;
                if cap > 0 && state.cloud_buffer.len() as i32 > cap {
                    let newest = state.cloud_buffer.pop_back();
                    state.cloud_buffer.clear();
                    state.cloud_buffer.extend(newest);
                }
                drop(state);
                wake.notify_one();
            }
        }
    }
}

/// Queue a scan for tf, dropping the oldest past `cap`; false (and not queued) when it is older than the last scan.
pub(crate) fn push_waiting_scan(state: &mut SharedState, scan: WaitingScan, cap: i32) -> bool {
    if scan.ts < state.last_scan_time {
        return false;
    }
    state.last_scan_time = scan.ts;
    state.waiting_scans.push_back(scan);
    if cap > 0 && state.waiting_scans.len() as i32 > cap {
        state.waiting_scans.pop_front();
    }
    true
}


#[cfg(test)]
mod tests {
    use super::*;
    use dimos_module::nalgebra::Vector3;

    /// One edge per (parent, child), nearest-sample lookups like dimos-module's tf buffer.
    #[derive(Default)]
    struct FakeTf {
        edges: Vec<(&'static str, &'static str, f64, Isometry3<f64>)>,
    }

    impl FakeTf {
        fn add(&mut self, parent: &'static str, child: &'static str, ts: f64, x: f64, yaw: f64) {
            let iso = Isometry3::new(Vector3::new(x, 0.0, 0.0), Vector3::new(0.0, 0.0, yaw));
            self.edges.push((parent, child, ts, iso));
        }
    }

    impl TfLookup for FakeTf {
        fn newest(&self, parent: &str, child: &str) -> Option<f64> {
            self.edges
                .iter()
                .filter(|(p, c, _, _)| {
                    (*p == parent && *c == child) || (*p == child && *c == parent)
                })
                .map(|(_, _, t, _)| *t)
                .reduce(f64::max)
        }
        fn transform(
            &self,
            parent: &str,
            child: &str,
            ts: f64,
            tolerance: Option<f64>,
        ) -> Option<Isometry3<f64>> {
            if parent == child {
                return Some(Isometry3::identity());
            }
            self.edges
                .iter()
                .filter_map(|(p, c, t, iso)| {
                    match (*p == parent, *c == child, *p == child, *c == parent) {
                        (true, true, _, _) => Some((*t, *iso)),
                        (_, _, true, true) => Some((*t, iso.inverse())),
                        _ => None,
                    }
                })
                .filter(|(t, _)| tolerance.is_none_or(|tol| (t - ts).abs() <= tol))
                .min_by(|a, b| (a.0 - ts).abs().total_cmp(&(b.0 - ts).abs()))
                .map(|(_, iso)| iso)
        }
    }

    fn scan(ts: f64, frame_id: &str) -> WaitingScan {
        WaitingScan {
            ts,
            frame_id: frame_id.into(),
            points: vec![[1.0, 0.0, 0.0]],
        }
    }

    fn ready(matched: ScanMatch) -> CloudWithPose {
        match matched {
            ScanMatch::Ready(cloud_with_pose) => cloud_with_pose,
            ScanMatch::Wait => panic!("waiting"),
            ScanMatch::TooOld => panic!("too old"),
        }
    }

    #[test]
    fn waits_until_tf_has_a_sample_at_or_after_the_scan() {
        let mut tf = FakeTf::default();
        tf.add("odom", "base_link", 1.0, 0.0, 0.0);
        assert!(matches!(
            match_scan(&tf, &scan(1.5, "base_link"), "odom", "base_link"),
            ScanMatch::Wait
        ));
        tf.add("odom", "base_link", 2.0, 2.0, 0.0);
        let posed = ready(match_scan(
            &tf,
            &scan(1.9, "base_link"),
            "odom",
            "base_link",
        ));
        assert_eq!(posed.pose.translation, [2.0, 0.0, 0.0]);
        assert!((posed.pose.second - 1.9).abs() < 1e-6);
    }

    #[test]
    fn a_scan_older_than_the_tf_buffer_is_too_old() {
        let mut tf = FakeTf::default();
        tf.add("odom", "base_link", 5.0, 0.0, 0.0);
        assert!(matches!(
            match_scan(&tf, &scan(1.0, "base_link"), "odom", "base_link"),
            ScanMatch::TooOld
        ));
    }

    #[test]
    fn a_fixed_frame_scan_is_put_in_the_body_frame() {
        // body 2 m along x and turned 90 degrees: the world point (1, 0, 0) sits 1 m behind it, at body (0, 1, 0)
        let mut tf = FakeTf::default();
        tf.add("world", "base_link", 1.0, 2.0, std::f64::consts::FRAC_PI_2);
        let posed = ready(match_scan(&tf, &scan(1.0, "world"), "world", "base_link"));
        let point = posed.cloud.expect("cloud")[0];
        assert!(point[0].abs() < 1e-5 && (point[1] - 1.0).abs() < 1e-5 && point[2].abs() < 1e-5);
    }

    #[test]
    fn a_sensor_frame_scan_is_moved_by_its_mount() {
        let mut tf = FakeTf::default();
        tf.add("odom", "base_link", 1.0, 0.0, 0.0);
        tf.add("base_link", "lidar", 1.0, 0.5, 0.0);
        let posed = ready(match_scan(&tf, &scan(1.0, "lidar"), "odom", "base_link"));
        assert_eq!(posed.cloud.expect("cloud")[0], [1.5, 0.0, 0.0]);
        // a mount with no sample at or after the scan holds it, though the pose has one
        tf.add("odom", "base_link", 2.0, 0.0, 0.0);
        assert!(matches!(
            match_scan(&tf, &scan(1.2, "lidar"), "odom", "base_link"),
            ScanMatch::Wait
        ));
    }

    #[test]
    fn the_waiting_queue_drops_the_oldest_and_out_of_order_scans() {
        let mut state = SharedState::default();
        for ts in [1.0, 2.0, 3.0] {
            assert!(push_waiting_scan(&mut state, scan(ts, "base_link"), 2));
        }
        assert!(!push_waiting_scan(&mut state, scan(2.5, "base_link"), 2));
        let queued: Vec<f64> = state.waiting_scans.iter().map(|s| s.ts).collect();
        assert_eq!(queued, [2.0, 3.0]);
    }
}

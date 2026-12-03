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

//! The graph publisher thread: new_keyframe, loop_closure_event and pose_graph records, newest snapshot first.

use std::sync::atomic::Ordering;
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use dimos_gsc_pgo::gsc_pgo::GscPgo;
use dimos_gsc_pgo::publish::{append_pose_changes, write_keyframes, GraphOutputs};
use tracing::{error, warn};

use crate::worker::Worker;

/// Next publish: O(1) graph and closure snapshots, whether a render asked for the graph since the last send (or-ed over
/// skips), data time.
struct Publish {
    keys: dimos_gsc_pgo::store::KeyFrames,
    closures: dimos_gsc_pgo::store::Closures,
    pose_graph_requested: bool,
    ts: f64,
}

/// (newest pending snapshot, stop), with its wakeup.
type PendingPublish = Arc<(Mutex<(Option<Publish>, bool)>, Condvar)>;

/// Publishes the O(map) graph records off the scan thread; a newer snapshot replaces an unsent one.
pub(crate) struct GraphPublisher {
    pending: PendingPublish,
}

impl GraphPublisher {
    pub(crate) fn spawn(worker: &Worker, frame_id: String) -> GraphPublisher {
        let pending: PendingPublish = Arc::default();
        let (shared, stop) = (Arc::clone(&pending), Arc::clone(&worker.stop));
        let (pose_graph, loop_closure_event) =
            (worker.pose_graph.clone(), worker.loop_closure_event.clone());
        let new_keyframe = worker.new_keyframe.clone();
        let (rt, dump_path) = (worker.rt.clone(), worker.config.dump_path.clone());
        let event_config = worker.config.pgo();
        std::thread::Builder::new()
            .name("gsc-publish".into())
            .spawn(move || {
                let mut outputs = GraphOutputs::new(&event_config);
                let publish = |out: &dyn Fn() -> Result<(), String>, what: &str| {
                    if let Err(e) = out() {
                        error!(error = %e, "{what} failed to publish");
                    }
                };
                loop {
                    let next = {
                        let (lock, ready) = &*shared;
                        let mut state = lock.lock().expect("publisher");
                        while state.0.is_none() && !state.1 {
                            let (guard, _) = ready
                                .wait_timeout(state, Duration::from_secs(1))
                                .expect("publisher");
                            state = guard;
                            if stop.load(Ordering::Relaxed) && state.0.is_none() {
                                return;
                            }
                        }
                        match state.0.take() {
                            Some(next) => next,
                            None => return,
                        }
                    };
                    let Publish {
                        keys,
                        closures,
                        pose_graph_requested,
                        ts,
                    } = next;
                    let messages =
                        outputs.step(&keys, &closures, pose_graph_requested, ts, &frame_id);
                    if let Some(records) = &messages.new_keyframe {
                        publish(
                            &|| {
                                rt.block_on(new_keyframe.publish(records))
                                    .map_err(|e| e.to_string())
                            },
                            "new_keyframe",
                        );
                    }
                    if let Some((records, changes)) = &messages.loop_closure_event {
                        publish(
                            &|| {
                                rt.block_on(loop_closure_event.publish(records))
                                    .map_err(|e| e.to_string())
                            },
                            "loop_closure_event",
                        );
                        if !dump_path.is_empty() {
                            let appended = std::fs::OpenOptions::new()
                                .create(true)
                                .append(true)
                                .open(format!("{dump_path}.closures"))
                                .and_then(|mut file| append_pose_changes(&mut file, ts, changes));
                            if let Err(e) = appended {
                                warn!(error = %e, "Failed to dump the loop closure.");
                            }
                        }
                    }
                    if let Some(records) = &messages.pose_graph {
                        publish(
                            &|| {
                                rt.block_on(pose_graph.publish(records))
                                    .map_err(|e| e.to_string())
                            },
                            "pose_graph",
                        );
                    }
                    if !dump_path.is_empty() {
                        if let Err(e) = write_keyframes(dump_path.as_ref(), &keys) {
                            warn!(error = %e, "Failed to dump the keyframes.");
                        }
                    }
                }
            })
            .expect("spawn graph publisher thread");
        GraphPublisher { pending }
    }
    /// Hand over the current graph; an unsent older one is replaced, its request flag kept.
    pub(crate) fn send(&self, pgo: &GscPgo, pose_graph_requested: bool, ts: f64) {
        let (lock, ready) = &*self.pending;
        let mut state = lock.lock().expect("publisher");
        let requested =
            pose_graph_requested || state.0.as_ref().is_some_and(|p| p.pose_graph_requested);
        state.0 = Some(Publish {
            keys: pgo.key_poses().clone(),
            closures: pgo.committed_closures().clone(),
            pose_graph_requested: requested,
            ts,
        });
        ready.notify_one();
    }
}

impl Drop for GraphPublisher {
    fn drop(&mut self) {
        let (lock, ready) = &*self.pending;
        lock.lock().expect("publisher").1 = true;
        ready.notify_all();
    }
}

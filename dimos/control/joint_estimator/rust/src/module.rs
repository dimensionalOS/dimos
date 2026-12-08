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

//! JointEstimator on the graph: it asks the hardware modules for their USDs on `hardware_file_request` (each answers, or announces, on `hardware_file_response`), then poses the moving links each `joint_state` names (and the joints that follow them) on tf, stamped with the reading's time. Only the newest reading waits: one that arrives while another is being posed replaces any not yet started.

use std::collections::HashMap;
use std::io;
use std::sync::{Arc, Mutex};

use dimos_hardware_loader::wire::{self, File, HARDWARE_USD};
use dimos_module::{Input, Output, Tf, Transform};
use tokio::sync::watch;
use tokio::task::JoinHandle;

use crate::kinematics::Kinematics;
use crate::lcm_msgs::sensor_msgs::JointState;
use crate::lcm_msgs::std_msgs;

fn decode_file(bytes: &[u8]) -> io::Result<File> {
    wire::decode_file(bytes)
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "not a files.File"))
}

fn encode_uri(uri: &std_msgs::String) -> Vec<u8> {
    wire::encode_request(&uri.data)
}

#[derive(dimos_module::Module)]
#[module(setup = start, teardown = stop)]
pub struct JointEstimator {
    #[input(decode = JointState::decode, handler = on_joint_state)]
    joint_state: Input<JointState>,
    #[input(decode = decode_file, handler = on_hardware_file)]
    hardware_file_response: Input<File>,

    #[output(encode = encode_uri)]
    hardware_file_request: Output<std_msgs::String>,

    #[tf]
    tf: Tf,

    state: State,
}

/// The newest reading not yet posed, the joints known so far, and the task that poses.
pub struct State {
    newest: watch::Sender<Option<JointState>>,
    kinematics: Arc<Mutex<Kinematics>>,
    poser: Option<JoinHandle<()>>,
}

impl Default for State {
    fn default() -> Self {
        State {
            newest: watch::channel(None).0,
            kinematics: Arc::default(),
            poser: None,
        }
    }
}

impl JointEstimator {
    async fn start(&mut self) {
        let mut newest = self.state.newest.subscribe();
        let kinematics = self.state.kinematics.clone();
        let tf = self.tf.clone();
        self.state.poser = Some(tokio::spawn(async move {
            while newest.changed().await.is_ok() {
                let Some(reading) = newest.borrow_and_update().clone() else {
                    continue;
                };
                let named: HashMap<String, f64> = reading
                    .name
                    .iter()
                    .cloned()
                    .zip(reading.position.iter().copied())
                    .collect();
                let edges = kinematics
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .pose(&named);
                if edges.is_empty() {
                    continue;
                }
                let stamp =
                    reading.header.stamp.sec as f64 + reading.header.stamp.nsec as f64 * 1e-9;
                let transforms: Vec<Transform> = edges
                    .into_iter()
                    .map(|edge| Transform::new(edge.parent, edge.child, stamp, edge.pose))
                    .collect();
                if let Err(err) = tf.publish(&transforms).await {
                    tracing::info!(%err, "tf closed; the estimator is stopping");
                    return;
                }
            }
        }));
        let ask = std_msgs::String {
            data: HARDWARE_USD.to_string(),
        };
        if let Err(err) = self.hardware_file_request.publish(&ask).await {
            tracing::warn!(%err, "asking for the hardware USDs failed");
        }
    }

    async fn stop(&mut self) {
        if let Some(poser) = self.state.poser.take() {
            poser.abort();
        }
    }

    async fn on_joint_state(&mut self, msg: JointState) {
        self.state.newest.send_replace(Some(msg));
    }

    async fn on_hardware_file(&mut self, file: File) {
        if file.uri != HARDWARE_USD {
            return;
        }
        let text = String::from_utf8_lossy(&file.data);
        let mut kinematics = self
            .state
            .kinematics
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        match kinematics.add_served_usd(&text) {
            Ok(count) => tracing::info!(joints = count, "posing a hardware USD's moving joints"),
            Err(err) => tracing::warn!(%err, "a hardware USD's joints cannot be read"),
        }
    }
}

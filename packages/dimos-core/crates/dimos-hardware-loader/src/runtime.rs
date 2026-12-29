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

//! What every hardware module does besides its own work, as Python's HardwareModule does on start.

use std::any::Any;
use std::collections::BTreeMap;
use std::io;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use dimos_module::nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};
use serde::Deserialize;
use tokio::task::JoinHandle;
use tracing::{error, warn};

use dimos_module::tf::{Tf, Transform};
use dimos_module::time;
use dimos_module::{Builder, Input, ModuleTrait, Output, TraitRuntime, TraitStart};

use crate::wire::{decode_request, encode_file, File, REQUEST_STREAM, RESPONSE_STREAM};
use crate::{Hardware, HardwareFiles, HardwareUsd, JointPoser, TfEdge};
use dimos_module::lcm_msgs::sensor_msgs::JointState;

/// The stream a hardware module publishes its joint positions on, which its dynamic tf joints pose.
const JOINT_STATE_STREAM: &str = "joint_state";

/// The launch's `hardware` section: the USD and how it is published and checked.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct HardwareLaunch {
    usd: String,
    asset_root: Option<PathBuf>,
    usd_hashes: BTreeMap<String, String>,
    check_usd_skeleton: bool,
    static_tf_rate_hz: f64,
    namespace: String,
    attached_to: Option<String>,
    tf_frames_local: Vec<(String, String)>,
    mounts: Vec<(String, String)>,
    /// The moving joints (by name in its USD) it poses from its own joint_state onto tf, with the joints that mimic them; the wrapper resolves them from publish_dynamic_tf.
    dynamic_tf_joints: Vec<String>,
}

/// Python's `HardwareModule` (publishes the USD's static tf and serves its files); list it after `dimos_module::tf::TF_MODULE` in `#[module(traits(...))]`.
pub const HARDWARE_MODULE: ModuleTrait = ModuleTrait {
    name: "hardware",
    from_launch: hardware_runtime,
};

fn hardware_runtime(launch: &serde_json::Value) -> io::Result<Box<dyn TraitRuntime>> {
    let invalid = |message: String| io::Error::new(io::ErrorKind::InvalidData, message);
    let section = launch.get("hardware").ok_or_else(|| {
        invalid("a hardware module's launch has no 'hardware' section".to_string())
    })?;
    let launch: HardwareLaunch = serde_json::from_value(section.clone())
        .map_err(|e| invalid(format!("bad 'hardware' section: {e}")))?;
    Ok(Box::new(launch))
}

impl TraitRuntime for HardwareLaunch {
    fn claim(self: Box<Self>, builder: &mut Builder) -> TraitStart {
        let ports = HardwarePorts::claim(builder, !self.dynamic_tf_joints.is_empty());
        Box::pin(async move {
            let running = start(*self, ports).await?;
            Ok(Box::new(running) as Box<dyn Any + Send>)
        })
    }
}

/// The ports Python's HardwareModule declares, claimed for the library so the module's own struct does not name them.
struct HardwarePorts {
    clock: time::Clock,
    tf: Tf,
    tf_static: Output<dimos_module::lcm_msgs::tf2_msgs::TFMessage>,
    request: Input<String>,
    response: Output<File>,
    /// The module's own joint_state, which its dynamic tf joints pose onto tf.
    joint_state: Option<Input<JointState>>,
}

impl HardwarePorts {
    fn claim(builder: &mut Builder, poses_joints: bool) -> Self {
        Self {
            clock: builder.clock(),
            tf: builder.tf(),
            tf_static: builder.output("tf_static", encode_tf),
            request: builder.input(REQUEST_STREAM, decode_uri),
            response: builder.output(RESPONSE_STREAM, encode_file),
            joint_state: poses_joints
                .then(|| builder.input(JOINT_STATE_STREAM, JointState::decode)),
        }
    }
}

/// The running hardware work; dropping it stops all of it, as Python's stop does.
struct HardwareRunning {
    tasks: Vec<JoinHandle<()>>,
    // Held until teardown: dropping an output ends its publish worker, which stops the whole module.
    _tf: Tf,
    _tf_static: Output<dimos_module::lcm_msgs::tf2_msgs::TFMessage>,
}

impl Drop for HardwareRunning {
    fn drop(&mut self) {
        for task in &self.tasks {
            task.abort();
        }
    }
}

/// Publish the static edges (once on tf_static, then on tf at static_tf_rate_hz), and serve the files once the skeleton check passes.
async fn start(launch: HardwareLaunch, ports: HardwarePorts) -> io::Result<HardwareRunning> {
    let invalid = |message: String| io::Error::new(io::ErrorKind::InvalidData, message);
    let hardware = {
        let launch = launch.clone();
        tokio::task::spawn_blocking(move || -> Result<Hardware, String> {
            let usd = HardwareUsd::from_layer_in(&launch.usd, launch.asset_root.as_deref())
                .map_err(|e| e.to_string())?;
            Ok(Hardware {
                usd,
                usd_hashes: launch.usd_hashes,
                tf_frames_local: launch.tf_frames_local,
                mounts: launch.mounts,
                namespace: launch.namespace,
                attached_to: launch.attached_to,
            })
        })
        .await
        .map_err(|e| invalid(e.to_string()))?
        .map_err(|e| invalid(format!("the hardware USD cannot be read: {e}")))?
    };
    let static_edges = hardware
        .static_edges()
        .map_err(|e| invalid(e.to_string()))?;

    let HardwarePorts {
        clock,
        tf,
        tf_static,
        request,
        response,
        joint_state,
    } = ports;
    let mut tasks = Vec::new();
    if let Some(joint_state) = joint_state {
        let poser = hardware
            .joint_poser(&launch.dynamic_tf_joints)
            .map_err(|e| invalid(e.to_string()))?;
        tasks.push(tokio::spawn(publish_joints(tf.clone(), poser, joint_state)));
    }
    if !static_edges.is_empty() {
        let stamped = stamp(&static_edges, clock.seconds());
        tf_static
            .publish(&dimos_module::lcm_msgs::tf2_msgs::TFMessage {
                transforms: stamped.iter().map(dimos_module::tf::to_stamped).collect(),
            })
            .await?;
        if launch.static_tf_rate_hz > 0.0 {
            let period = Duration::from_secs_f64(1.0 / launch.static_tf_rate_hz);
            tasks.push(tokio::spawn(republish(
                clock.clone(),
                tf.clone(),
                static_edges,
                period,
            )));
        }
    }
    tasks.push(tokio::spawn(provide_files(
        clock,
        hardware,
        launch.check_usd_skeleton,
        request,
        response,
    )));
    Ok(HardwareRunning {
        tasks,
        _tf: tf,
        _tf_static: tf_static,
    })
}

/// Each joint reading's moving-joint edges on tf, stamped with the reading's time.
async fn publish_joints(tf: Tf, poser: JointPoser, mut joint_state: Input<JointState>) {
    while let Some(reading) = joint_state.recv().await {
        let edges = poser.pose(&reading.name, &reading.position);
        if edges.is_empty() {
            continue;
        }
        let time = &reading.header.stamp;
        let stamp_s = Duration::new(time.sec as u64, time.nsec as u32).as_secs_f64();
        if let Err(e) = tf.publish(&stamp(&edges, stamp_s)).await {
            warn!(error = %e, "could not publish the moving joints on tf");
        }
    }
}

async fn republish(clock: time::Clock, tf: Tf, static_edges: Vec<TfEdge>, period: Duration) {
    let mut ticker = clock.interval(period);
    loop {
        ticker.tick().await;
        if let Err(e) = tf.publish(&stamp(&static_edges, clock.seconds())).await {
            warn!(error = %e, "could not republish the static tf");
        }
    }
}

// Requests go unanswered until the USD passes the skeleton check; an asker then gets root.usda from the announcement.
async fn provide_files(
    clock: time::Clock,
    hardware: Hardware,
    check_usd_skeleton: bool,
    mut request: Input<String>,
    response: Output<File>,
) {
    // Set once the files are built, which is when requests start being answered.
    let files: Arc<std::sync::OnceLock<HardwareFiles>> = Arc::default();
    let build = {
        let files = Arc::clone(&files);
        tokio::task::spawn_blocking(move || -> Result<(String, Vec<u8>), String> {
            if check_usd_skeleton {
                let problems = hardware.skeleton_problems().map_err(|e| e.to_string())?;
                if !problems.is_empty() {
                    return Err(format!(
                        "its USD must be fixed, since what it provides could not be trusted:\n{}",
                        hardware.skeleton_report(&problems)
                    ));
                }
            }
            let built = hardware.files().map_err(|e| e.to_string())?;
            let (uri, data) = built.announcement();
            let announcement = (uri.to_string(), data.to_vec());
            files
                .set(built)
                .map_err(|_| "the hardware files were built twice".to_string())?;
            Ok(announcement)
        })
    };
    let announce = {
        let clock = clock.clone();
        let response = response.clone();
        async move {
            match build.await {
                Ok(Ok((uri, data))) => {
                    let file = File {
                        ts: clock.seconds(),
                        uri,
                        data,
                    };
                    if let Err(e) = response.publish(&file).await {
                        warn!(error = %e, "could not announce root.usda");
                    }
                }
                Ok(Err(e)) => error!("this hardware provides no files: {e}"),
                Err(e) => error!("the hardware files check stopped: {e}"),
            }
        }
    };
    let serve = async {
        while let Some(uri) = request.recv().await {
            let Some(files) = files.get() else {
                continue;
            };
            let data = files.reply(&uri);
            if let Err(e) = response
                .publish(&File {
                    ts: clock.seconds(),
                    uri,
                    data,
                })
                .await
            {
                warn!(error = %e, "could not answer a hardware file request");
            }
        }
    };
    tokio::join!(announce, serve);
}

fn stamp(edges: &[TfEdge], ts: f64) -> Vec<Transform> {
    edges
        .iter()
        .map(|edge| {
            let [x, y, z] = edge.translation;
            let [qx, qy, qz, qw] = edge.rotation;
            let rotation = UnitQuaternion::from_quaternion(Quaternion::new(qw, qx, qy, qz));
            Transform::new(
                edge.parent.clone(),
                edge.child.clone(),
                ts,
                Isometry3::from_parts(Translation3::new(x, y, z), rotation),
            )
        })
        .collect()
}

fn encode_tf(msg: &dimos_module::lcm_msgs::tf2_msgs::TFMessage) -> Vec<u8> {
    msg.encode()
}

fn decode_uri(bytes: &[u8]) -> io::Result<String> {
    decode_request(bytes)
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "not a std_msgs.String"))
}

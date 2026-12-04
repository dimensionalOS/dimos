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

//! What every `kind = hardware` module does besides its own work, as Python's HardwareModule does on start.

use std::collections::BTreeMap;
use std::io;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};
use serde::Deserialize;
use tokio::task::JoinHandle;
use tracing::{error, warn};

use crate::module::{Builder, Input, Output};
use crate::tf::{Tf, Transform};
use crate::time::now_secs;
use crate::usd::hardware::{Hardware, HardwareFiles, HardwareUsd, TfEdge};
use crate::usd::wire::{decode_request, encode_file, File};

/// The launch's `hardware` section: the USD and how it is published and checked.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct HardwareLaunch {
    usd: String,
    asset_root: Option<PathBuf>,
    usd_hashes: BTreeMap<String, String>,
    check_usd_skeleton: bool,
    static_tf_rate_hz: f64,
    namespace: String,
    attached_to: Option<String>,
    tf_frames_local: Vec<(String, String)>,
    mounts: Vec<(String, String)>,
}

/// The ports Python's HardwareModule declares, claimed for the library so the module's own struct does not name them.
pub(crate) struct HardwarePorts {
    tf: Tf,
    tf_static: Output<lcm_msgs::tf2_msgs::TFMessage>,
    request: Input<String>,
    response: Output<File>,
}

impl HardwarePorts {
    pub(crate) fn claim(builder: &mut Builder) -> Self {
        Self {
            tf: builder.tf(),
            tf_static: builder.output("tf_static", encode_tf),
            request: builder.input("hardware_file_request", decode_uri),
            response: builder.output("hardware_file_response", encode_file),
        }
    }
}

/// The running hardware work; dropping it stops all of it, as Python's stop does.
pub(crate) struct HardwareRunning {
    tasks: Vec<JoinHandle<()>>,
    // Held until teardown: dropping an output ends its publish worker, which stops the whole module.
    _tf: Tf,
    _tf_static: Output<lcm_msgs::tf2_msgs::TFMessage>,
}

impl Drop for HardwareRunning {
    fn drop(&mut self) {
        for task in &self.tasks {
            task.abort();
        }
    }
}

/// Publish the static edges (once on tf_static, then on tf at static_tf_rate_hz), and serve the files once the skeleton check passes.
pub(crate) async fn start(
    launch: HardwareLaunch,
    ports: HardwarePorts,
) -> io::Result<HardwareRunning> {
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
        tf,
        tf_static,
        request,
        response,
    } = ports;
    let mut tasks = Vec::new();
    if !static_edges.is_empty() {
        let stamped = stamp(&static_edges, now_secs());
        tf_static
            .publish(&lcm_msgs::tf2_msgs::TFMessage {
                transforms: stamped.iter().map(crate::tf::to_stamped).collect(),
            })
            .await?;
        if launch.static_tf_rate_hz > 0.0 {
            let period = Duration::from_secs_f64(1.0 / launch.static_tf_rate_hz);
            tasks.push(tokio::spawn(republish(tf.clone(), static_edges, period)));
        }
    }
    tasks.push(tokio::spawn(provide_files(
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

async fn republish(tf: Tf, static_edges: Vec<TfEdge>, period: Duration) {
    let mut ticker = tokio::time::interval(period);
    loop {
        ticker.tick().await;
        if let Err(e) = tf.publish(&stamp(&static_edges, now_secs())).await {
            warn!(error = %e, "could not republish the static tf");
        }
    }
}

// Requests go unanswered until the USD passes the skeleton check; an asker then gets root.usda from the announcement.
async fn provide_files(
    hardware: Hardware,
    check_usd_skeleton: bool,
    mut request: Input<String>,
    response: Output<File>,
) {
    let ready: Arc<AtomicBool> = Arc::default();
    let files: Arc<std::sync::OnceLock<HardwareFiles>> = Arc::default();
    let build = {
        let (ready, files) = (Arc::clone(&ready), Arc::clone(&files));
        tokio::task::spawn_blocking(move || -> Result<(), String> {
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
            let _ = files.set(built);
            ready.store(true, Ordering::Release);
            Ok(())
        })
    };
    let announce = {
        let response = response.clone();
        let files = Arc::clone(&files);
        async move {
            match build.await {
                Ok(Ok(())) => {
                    let (uri, data) = files.get().expect("set before ready").announcement();
                    let file = File {
                        ts: now_secs(),
                        uri: uri.to_string(),
                        data: data.to_vec(),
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
            if !ready.load(Ordering::Acquire) {
                continue;
            }
            let data = files.get().expect("set before ready").reply(&uri);
            if let Err(e) = response
                .publish(&File {
                    ts: now_secs(),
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

fn encode_tf(msg: &lcm_msgs::tf2_msgs::TFMessage) -> Vec<u8> {
    msg.encode()
}

fn decode_uri(bytes: &[u8]) -> io::Result<String> {
    decode_request(bytes)
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "not a std_msgs.String"))
}

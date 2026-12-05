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

//! A hardware module run end to end on an in-memory transport: tf_static, the republisher, the files, and a fetcher on a module's own transport.

use std::collections::HashMap;
use std::io;
use std::sync::Arc;

use dimos_hardware_loader::{wire, HardwareFileChannels, HardwareModule, HardwareUsds, Options};
use dimos_module::transport::Dispatch;
use dimos_module::{run_until, Builder, Module, ModuleTransport, NoConfig, Output, Transport};
use dimos_tf::TfModule;
use tokio::sync::{mpsc, watch};

const CAMERA_USD: &str = r#"#usda 1.0
(defaultPrim = "camera")
def Xform "camera" {
    def Xform "camera_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
def Xform "optical" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
    double3 xformOp:translate = (0.02, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
    }
    def PhysicsFixedJoint "optical_joint" {
rel physics:body0 = </camera/camera_link>
rel physics:body1 = </camera/camera_link/optical>
point3f physics:localPos0 = (0.02, 0, 0)
    }
}
"#;

#[derive(dimos_module::Module)]
#[module(traits(TfModule, HardwareModule))]
struct Camera {}

/// The camera's launch line, its ports on `topics`.
fn launch(topics: &[(&str, &str)]) -> serde_json::Value {
    let topics: HashMap<&str, &str> = topics.iter().copied().collect();
    serde_json::json!({
        "topics": topics,
        "traits": ["tf", "hardware"],
        "config": null,
        "tf": {
            "frames": {
                "camera": "wrist/camera",
                "camera/camera_link": "wrist/camera/camera_link",
                "camera/camera_link/optical": "wrist/optical_frame",
                "optical_frame": "wrist/optical_frame",
            },
            "edges": [
                ["wrist", "wrist/camera"],
                ["wrist/camera", "wrist/camera/camera_link"],
                ["wrist/camera/camera_link", "wrist/optical_frame"],
            ],
            "skip_tf_checks": false,
        },
        "hardware": {
            "usd": CAMERA_USD,
            "asset_root": null,
            "usd_hashes": {},
            "check_usd_skeleton": true,
            "static_tf_rate_hz": 100.0,
            "namespace": "wrist",
            "attached_to": "wrist",
            "tf_frames_local": [["optical_frame", "camera/camera_link/optical"]],
            "mounts": [],
        },
    })
}

type Publishes = mpsc::UnboundedSender<(String, Vec<u8>)>;

/// Records each publish's channel and hands each subscription back to the test.
#[derive(Default)]
struct Recording {
    published: std::sync::Mutex<Option<Publishes>>,
    subscribed: std::sync::Mutex<HashMap<String, Dispatch>>,
}

impl Transport for Recording {
    async fn publish(&self, channel: &str, data: Vec<u8>) -> io::Result<()> {
        if let Some(published) = self.published.lock().unwrap().as_ref() {
            published
                .send((channel.to_string(), data))
                .map_err(|_| io::Error::other("the test stopped listening"))?;
        }
        Ok(())
    }

    async fn subscribe(&self, channel: &str, on_msg: Dispatch) -> io::Result<()> {
        self.subscribed
            .lock()
            .unwrap()
            .insert(channel.to_string(), on_msg);
        Ok(())
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_hardware_module_keeps_running_after_publishing_its_static_tf() {
    let json = launch(&[
        ("tf", "/tf"),
        ("tf_static", "/tf_static"),
        ("hardware_file_request", "/req"),
        ("hardware_file_response", "/res"),
    ]);
    let transport = Arc::new(Recording::default());
    let (published, mut publishes) = mpsc::unbounded_channel();
    *transport.published.lock().unwrap() = Some(published);
    let (stop, shutdown) = watch::channel(false);
    let mut running = tokio::spawn(run_until::<Camera, Recording>(
        Arc::clone(&transport),
        json,
        shutdown,
    ));
    let edges = |bytes: Vec<u8>| -> Vec<(String, String)> {
        let msg = lcm_msgs::tf2_msgs::TFMessage::decode(&bytes).unwrap();
        msg.transforms
            .into_iter()
            .map(|t| (t.header.frame_id, t.child_frame_id))
            .collect()
    };
    let expected = vec![
        (
            "wrist/camera/camera_link".to_string(),
            "wrist/optical_frame".to_string(),
        ),
        (
            "wrist/camera".to_string(),
            "wrist/camera/camera_link".to_string(),
        ),
        ("wrist".to_string(), "wrist/camera".to_string()),
    ];
    let mut first =
        first_on_each(&mut publishes, &mut running, &["/tf_static", "/tf", "/res"]).await;
    assert_eq!(edges(first.remove("/tf_static").unwrap()), expected);
    assert_eq!(edges(first.remove("/tf").unwrap()), expected);
    let announced = wire::decode_file(&first.remove("/res").unwrap()).unwrap();
    assert_eq!(announced.uri, "root.usda");
    assert!(String::from_utf8(announced.data)
        .unwrap()
        .contains("dimos:namespace = \"wrist\""));
    // A request answered after tf_static went out shows the module is still serving.
    let request = transport.subscribed.lock().unwrap()["/req"].clone();
    request.deliver(&wire::encode_request("files/nothing.usda"));
    let reply =
        wire::decode_file(&first_on_each(&mut publishes, &mut running, &["/res"]).await["/res"])
            .unwrap();
    assert_eq!(
        (reply.uri.as_str(), reply.data.len()),
        ("files/nothing.usda", 0)
    );
    stop.send(true).unwrap();
    running.await.unwrap().expect("a clean stop");
}

/// The first message published on each of `channels`, failing as soon as the module stops instead.
async fn first_on_each(
    publishes: &mut mpsc::UnboundedReceiver<(String, Vec<u8>)>,
    running: &mut tokio::task::JoinHandle<io::Result<()>>,
    channels: &[&str],
) -> HashMap<String, Vec<u8>> {
    let mut first = HashMap::new();
    while first.len() < channels.len() {
        tokio::select! {
            published = publishes.recv() => {
                let (on, data) = published.expect("the transport outlives the test");
                if channels.contains(&on.as_str()) {
                    first.entry(on).or_insert(data);
                }
            }
            stopped = &mut *running => panic!("the module stopped before publishing on {channels:?}: {stopped:?}"),
        }
    }
    first
}

/// Delivers each publish to every subscriber of its channel in this process.
#[derive(Default)]
struct Loopback {
    subscribers: std::sync::Mutex<HashMap<String, Vec<Dispatch>>>,
}

impl Transport for Loopback {
    async fn publish(&self, channel: &str, data: Vec<u8>) -> io::Result<()> {
        let subscribers = self.subscribers.lock().unwrap().get(channel).cloned();
        for subscriber in subscribers.unwrap_or_default() {
            subscriber.deliver(&data);
        }
        Ok(())
    }

    async fn subscribe(&self, channel: &str, on_msg: Dispatch) -> io::Result<()> {
        self.subscribers
            .lock()
            .unwrap()
            .entry(channel.to_string())
            .or_default()
            .push(on_msg);
        Ok(())
    }
}

/// Fetches the wrist camera's USD on its own transport and publishes the composition once.
struct Watcher {
    usds: HardwareUsds<ModuleTransport>,
    composed: Output<String>,
}

impl Module for Watcher {
    type Config = NoConfig;

    fn build(builder: &mut Builder, _: NoConfig) -> Self {
        Watcher {
            usds: HardwareUsds::for_module(
                builder,
                HardwareFileChannels::lcm(),
                "wrist",
                Options::default(),
            )
            .expect("a fetcher"),
            composed: builder.output("composed", |usda: &String| usda.as_bytes().to_vec()),
        }
    }

    async fn setup(&mut self) {
        self.usds
            .add_namespace("wrist")
            .await
            .expect("subscribes on the module's transport");
    }

    async fn handle(&mut self) {
        let mut changes = self.usds.changes();
        let composed = loop {
            if let Some(composed) = self.usds.composed() {
                break composed;
            }
            changes
                .changed()
                .await
                .expect("the fetcher lives as long as the module");
        };
        self.composed
            .publish(&composed.usda.to_string())
            .await
            .expect("published");
        std::future::pending::<()>().await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_modules_usd_fetcher_runs_on_the_modules_own_transport() {
    let transport = Arc::new(Loopback::default());
    let (composed_tx, mut composed_rx) = mpsc::unbounded_channel();
    transport
        .subscribe(
            "/composed",
            Arc::new(move |bytes: &[u8]| {
                composed_tx
                    .send(String::from_utf8_lossy(bytes).into_owned())
                    .expect("the test listens until the watcher publishes");
            }),
        )
        .await
        .unwrap();
    let channels = HardwareFileChannels::lcm();
    let (stop, shutdown) = watch::channel(false);
    let camera = tokio::spawn(run_until::<Camera, Loopback>(
        Arc::clone(&transport),
        launch(&[
            ("tf", "/tf"),
            ("tf_static", "/tf_static"),
            ("hardware_file_request", &channels.request_channel("wrist")),
            (
                "hardware_file_response",
                &channels.response_channel("wrist"),
            ),
        ]),
        shutdown.clone(),
    ));
    let watcher = tokio::spawn(run_until::<Watcher, Loopback>(
        Arc::clone(&transport),
        serde_json::json!({"topics": {"composed": "/composed"}, "config": null}),
        shutdown,
    ));
    let (mut camera, mut watcher) = (camera, watcher);
    let usda = tokio::select! {
        usda = composed_rx.recv() => usda.expect("a composition"),
        stopped = &mut camera => panic!("the camera stopped: {stopped:?}"),
        stopped = &mut watcher => panic!("the watcher stopped: {stopped:?}"),
    };
    assert!(usda.contains("dimos:namespace = \"wrist\""), "{usda}");
    stop.send(true).unwrap();
    for module in [camera, watcher] {
        module.await.unwrap().expect("a clean stop");
    }
}

#[tokio::test]
async fn a_hardware_launch_without_its_section_is_refused() {
    let mut json = launch(&[]);
    json.as_object_mut().unwrap().remove("hardware");
    let (_stop, shutdown) = watch::channel(false);
    let err = run_until::<Camera, Recording>(Arc::new(Recording::default()), json, shutdown)
        .await
        .unwrap_err();
    assert!(err.to_string().contains("no 'hardware' section"), "{err}");
}

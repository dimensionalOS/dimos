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

//! A hardware module run end to end on an in-memory transport: tf_static, the republisher, the files, and a fetcher started before or after it.

use std::collections::HashMap;
use std::io;
use std::sync::Arc;

use dimos_hardware_loader::{lcm_msgs, wire, HardwareFileChannels, HardwareUsds, Options};
use dimos_module::transport::Dispatch;
use dimos_module::{run_until, Module, Transport};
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
#[module(traits(dimos_module::tf::TF_MODULE, dimos_hardware_loader::HARDWARE_MODULE))]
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
            "dynamic_tf_joints": [],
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
        let msg = dimos_module::lcm_msgs::tf2_msgs::TFMessage::decode(&bytes).unwrap();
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

/// The wrist camera, started on `transport` until `shutdown` flips.
fn spawn_camera(
    transport: &Arc<Loopback>,
    channels: &HardwareFileChannels,
    shutdown: watch::Receiver<bool>,
) -> tokio::task::JoinHandle<io::Result<()>> {
    tokio::spawn(run_until::<Camera, Loopback>(
        Arc::clone(transport),
        launch(&[
            ("tf", "/tf"),
            ("tf_static", "/tf_static"),
            ("hardware_file_request", &channels.request_channel("wrist")),
            (
                "hardware_file_response",
                &channels.response_channel("wrist"),
            ),
        ]),
        shutdown,
    ))
}

/// A fetcher of the wrist that never re-asks, so only its one ask or the camera's announcement can answer it.
fn ask_once(transport: &Arc<Loopback>, channels: HardwareFileChannels) -> HardwareUsds<Loopback> {
    let options = Options {
        reask_interval: None,
        ..Options::default()
    };
    HardwareUsds::new(Arc::clone(transport), channels, "wrist", options).expect("a fetcher")
}

/// The fetcher's composition once it has one, failing as soon as the camera stops instead.
async fn composed_usda(
    usds: &HardwareUsds<Loopback>,
    camera: &mut tokio::task::JoinHandle<io::Result<()>>,
) -> String {
    let mut changes = usds.changes();
    loop {
        if let Some(composed) = usds.composed() {
            return composed.usda.to_string();
        }
        tokio::select! {
            changed = changes.changed() => changed.expect("the fetcher lives as long as the test"),
            stopped = &mut *camera => panic!("the camera stopped: {stopped:?}"),
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_fetcher_started_first_gets_the_cameras_announcement() {
    let transport = Arc::new(Loopback::default());
    let channels = HardwareFileChannels::lcm();
    let usds = ask_once(&transport, channels.clone());
    // Nothing answers this ask yet.
    usds.add_namespace("wrist").await.expect("subscribed");
    let (stop, shutdown) = watch::channel(false);
    let mut camera = spawn_camera(&transport, &channels, shutdown);
    let usda = composed_usda(&usds, &mut camera).await;
    assert!(usda.contains("dimos:namespace = \"wrist\""), "{usda}");
    stop.send(true).unwrap();
    camera.await.unwrap().expect("a clean stop");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_fetcher_started_later_is_answered_its_one_ask() {
    let transport = Arc::new(Loopback::default());
    let channels = HardwareFileChannels::lcm();
    let (announced_tx, mut announced) = mpsc::unbounded_channel();
    transport
        .subscribe(
            &channels.response_channel("wrist"),
            Arc::new(move |_: &[u8]| {
                let _ = announced_tx.send(());
            }),
        )
        .await
        .unwrap();
    let (stop, shutdown) = watch::channel(false);
    let mut camera = spawn_camera(&transport, &channels, shutdown);
    // Its announcement went out before the fetcher existed.
    tokio::select! {
        _ = announced.recv() => {}
        stopped = &mut camera => panic!("the camera stopped: {stopped:?}"),
    }
    let usds = ask_once(&transport, channels);
    usds.add_namespace("wrist").await.expect("subscribed");
    let usda = composed_usda(&usds, &mut camera).await;
    assert!(usda.contains("dimos:namespace = \"wrist\""), "{usda}");
    stop.send(true).unwrap();
    camera.await.unwrap().expect("a clean stop");
}

#[test]
fn a_hardware_launch_without_its_section_is_refused() {
    let mut json = launch(&[]);
    json.as_object_mut().unwrap().remove("hardware");
    assert!(Camera::TRAITS
        .iter()
        .any(|t| (t.from_launch)(&json).is_err()));
}

#[tokio::test]
async fn moving_joints_keep_signed_reading_times() {
    let mut json = launch(&[
        ("tf", "/tf"),
        ("tf_static", "/tf_static"),
        ("hardware_file_request", "/req"),
        ("hardware_file_response", "/res"),
        ("joint_state", "/joint_state"),
    ]);
    let hw = &mut json["hardware"];
    hw["usd"] = CAMERA_USD
        .replace("PhysicsFixedJoint", "PhysicsRevoluteJoint")
        .into();
    hw["dynamic_tf_joints"] = serde_json::json!(["optical_joint"]);
    hw["static_tf_rate_hz"] = 0.0.into();

    let transport = Arc::new(Recording::default());
    let (published, mut publishes) = mpsc::unbounded_channel();
    *transport.published.lock().unwrap() = Some(published);
    let (stop, shutdown) = watch::channel(false);
    let mut running = tokio::spawn(run_until::<Camera, Recording>(
        Arc::clone(&transport),
        json,
        shutdown,
    ));
    first_on_each(&mut publishes, &mut running, &["/res"]).await;
    let input = transport.subscribed.lock().unwrap()["/joint_state"].clone();
    let mut reading = lcm_msgs::sensor_msgs::JointState {
        name: vec!["wrist/optical_joint".into()],
        position: vec![0.25],
        ..Default::default()
    };
    for (sec, nsec, expected) in [(-1, -250_000_000, (-2, 750_000_000)), (42, 0, (42, 0))] {
        reading.header.stamp = lcm_msgs::std_msgs::Time { sec, nsec };
        input.deliver(&reading.encode());
        let next = first_on_each(&mut publishes, &mut running, &["/tf"]);
        let sent = tokio::time::timeout(std::time::Duration::from_secs(5), next)
            .await
            .unwrap();
        let msg = dimos_module::lcm_msgs::tf2_msgs::TFMessage::decode(&sent["/tf"]).unwrap();
        let stamp = &msg.transforms[0].header.stamp;
        assert_eq!((stamp.sec, stamp.nsec), expected);
    }
    stop.send(true).unwrap();
    running.await.unwrap().expect("a clean stop");
}

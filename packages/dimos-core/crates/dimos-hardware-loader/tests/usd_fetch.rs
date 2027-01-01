// Copyright 2026-2027 Dimensional Inc.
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

//! Fetching from fake HardwareModules speaking dimos's wire format, over an in-memory transport, zenoh and LCM.

mod common;

#[path = "common/fixtures.rs"]
mod fixtures;

use std::collections::{BTreeMap, HashMap};
use std::io;
use std::sync::LazyLock;
use std::sync::{Arc, Mutex};

use dimos_hardware_loader::wire::{self, HardwareFileChannels, HARDWARE_USD};
use dimos_hardware_loader::{Added, FetchError, HardwareUsds, Options, Waiting};
use dimos_module::transport::Dispatch;
use dimos_module::{LcmTransport, Transport, ZenohTransport};
use dimos_usd::layers;
use tokio::sync::{mpsc, Notify};

static FRAME: LazyLock<Vec<u8>> = LazyLock::new(|| fixture("usd/frame.usda"));
static ARM: LazyLock<Vec<u8>> = LazyLock::new(|| fixture("usd/arm.usda"));
static GRIPPER: LazyLock<Vec<u8>> = LazyLock::new(|| fixture("usd/gripper.usda"));
static M20: LazyLock<Vec<u8>> = LazyLock::new(|| fixture("usd/m20.usda"));

fn fixture(path: &str) -> Vec<u8> {
    std::fs::read(fixtures::fixtures().join(path)).expect("the fixture reads")
}

/// `std_msgs.String("root.usda")` as dimos's Python encodes it (`String("root.usda").lcm_encode()`).
const ROOT_USDA_REQUEST: &str = "21bf37099b9d5e150000000a726f6f742e7573646100";

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|byte| format!("{byte:02x}")).collect()
}

/// A transport delivering each publish to the subscribers in this process, recording every channel touched.
#[derive(Default)]
struct Loopback {
    subscribers: Mutex<HashMap<String, Vec<Dispatch>>>,
    published: Mutex<Vec<String>>,
    /// Woken after each publish is recorded.
    publish_happened: Notify,
}

impl Transport for Loopback {
    async fn publish(&self, channel: &str, data: Vec<u8>) -> io::Result<()> {
        self.published
            .lock()
            .expect("unpoisoned")
            .push(channel.to_string());
        self.publish_happened.notify_one();
        let subscribers = self
            .subscribers
            .lock()
            .expect("unpoisoned")
            .get(channel)
            .cloned()
            .unwrap_or_default();
        for subscriber in subscribers {
            subscriber.deliver(&data);
        }
        Ok(())
    }

    async fn subscribe(&self, channel: &str, on_msg: Dispatch) -> io::Result<()> {
        self.subscribers
            .lock()
            .expect("unpoisoned")
            .entry(channel.to_string())
            .or_default()
            .push(on_msg);
        Ok(())
    }
}

/// A fake HardwareModule at `namespace`: answers each uri it holds, empty for any other; records each request's bytes.
async fn fake_module<T: Transport>(
    transport: &Arc<T>,
    channels: &HardwareFileChannels,
    namespace: &str,
    files: BTreeMap<String, Vec<u8>>,
) -> Arc<Mutex<Vec<Vec<u8>>>> {
    let (sender, mut requests) = mpsc::unbounded_channel::<Vec<u8>>();
    let seen = Arc::new(Mutex::new(Vec::new()));
    let on_request = move |bytes: &[u8]| {
        let _ = sender.send(bytes.to_vec());
    };
    transport
        .subscribe(&channels.request_channel(namespace), Arc::new(on_request))
        .await
        .expect("a request subscription");
    let (recorded, transport, response_channel) = (
        seen.clone(),
        transport.clone(),
        channels.response_channel(namespace),
    );
    tokio::spawn(async move {
        while let Some(request) = requests.recv().await {
            recorded.lock().expect("unpoisoned").push(request.clone());
            let uri = wire::decode_request(&request).expect("a std_msgs.String request");
            let data = files.get(&uri).cloned().unwrap_or_default();
            let reply = wire::encode_file(&wire::File { ts: 1.0, uri, data });
            transport
                .publish(&response_channel, reply)
                .await
                .expect("a reply");
        }
    });
    seen
}

/// Wait until `done` holds for the fetcher, checking again after each reply it stores.
async fn until<T: Transport>(
    usds: &HardwareUsds<T>,
    what: &str,
    done: impl Fn(&HardwareUsds<T>) -> bool,
) {
    let mut replies = usds.replies();
    while !done(usds) {
        if replies.changed().await.is_err() {
            panic!(
                "the fetcher stopped before {what}; waiting: {:?}; problems: {:?}",
                usds.waiting(),
                usds.problems()
            );
        }
    }
}

/// Two modules answer, a third only announces itself; the tf frames of the gripper find all three namespaces.
async fn parts_are_fetched_and_composed<T: Transport>(
    transport: Arc<T>,
    channels: HardwareFileChannels,
) {
    let served = |raw, namespace, mounts: &[(&str, &str)]| {
        common::served_usd(raw, namespace, mounts)
            .expect("served")
            .into_bytes()
    };
    let frame = served(
        FRAME.as_slice(),
        "robot",
        &[("Frame/base_link/left_mount", "left_arm")],
    );
    let root_requests = fake_module(
        &transport,
        &channels,
        "robot",
        BTreeMap::from([(HARDWARE_USD.to_string(), frame)]),
    )
    .await;
    let arm = served(
        ARM.as_slice(),
        "robot/left_arm",
        &[("Arm/link1/link2/wrist", "gripper")],
    );
    let _arm = fake_module(
        &transport,
        &channels,
        "robot/left_arm",
        BTreeMap::from([(HARDWARE_USD.to_string(), arm)]),
    )
    .await;

    let usds = HardwareUsds::new(
        transport.clone(),
        channels.clone(),
        "robot",
        Options::default(),
    )
    .expect("a fetcher");
    // The tf hack: one gripper frame asks its namespace and every one above it, at or under the base.
    let added = usds
        .add_frame("robot/left_arm/gripper/Gripper")
        .await
        .expect("added");
    assert_eq!(added, ["robot/left_arm/gripper", "robot/left_arm", "robot"]);
    assert_eq!(
        usds.add_frame("/robot/left_arm/gripper/Gripper").await,
        Ok(Vec::new())
    );
    assert_eq!(usds.add_namespace("robot").await, Ok(Added::Known));
    until(&usds, "the arm on the frame", |usds| {
        usds.composed().is_some_and(|c| c.mounted.len() == 1)
    })
    .await;
    assert_eq!(
        usds.waiting(),
        [Waiting::Usd {
            namespace: "robot/left_arm/gripper".to_string()
        }]
    );
    let first = usds.generation();
    assert!(first >= 1);

    // An unsolicited announcement, as a HardwareModule publishes once it can answer.
    let gripper = served(GRIPPER.as_slice(), "robot/left_arm/gripper", &[]);
    let announcement = wire::encode_file(&wire::File {
        ts: 2.0,
        uri: HARDWARE_USD.to_string(),
        data: gripper,
    });
    transport
        .publish(
            &channels.response_channel("robot/left_arm/gripper"),
            announcement,
        )
        .await
        .expect("an announcement");
    until(&usds, "the gripper on the arm", |usds| {
        usds.composed().is_some_and(|c| c.mounted.len() == 2)
    })
    .await;
    assert!(usds.waiting().is_empty(), "{:?}", usds.waiting());
    let composed = usds.composed().expect("a composition");
    assert!(composed.generation > first);
    assert_eq!(composed.root, "robot");
    let prims: Vec<(&str, &str)> = composed
        .mounted
        .iter()
        .map(|mounted| (mounted.namespace.as_str(), mounted.prim.as_str()))
        .collect();
    assert_eq!(
        prims,
        [
            ("robot/left_arm", "/robot/Frame/base_link/left_mount"),
            (
                "robot/left_arm/gripper",
                "/robot/Frame/base_link/left_mount/Arm/link1/link2/wrist"
            ),
        ]
    );
    let world = layers::parse(composed.usda.as_bytes(), "").expect("the composition parses");
    let frames = layers::world_frame_prims(&world).expect("its frames");
    assert_eq!(
        frames
            .get("robot/left_arm/gripper")
            .map(|path| path.as_str()),
        Some("/robot/Frame/base_link/left_mount/Arm/link1/link2/wrist")
    );
    // The root was asked in exactly the encoding dimos's Python sends.
    let seen = root_requests.lock().expect("unpoisoned").clone();
    assert!(seen.iter().any(|request| hex(request) == ROOT_USDA_REQUEST));
}

async fn the_m20_and_its_meshes_are_fetched_when_asked<T: Transport>(
    transport: Arc<T>,
    channels: HardwareFileChannels,
) {
    let usd = layers::parse(M20.as_slice(), "").expect("the M20 parses");
    let mut files = BTreeMap::from([(HARDWARE_USD.to_string(), M20.to_vec())]);
    for mesh in layers::asset_paths(&usd).expect("the M20 lists its meshes") {
        files.insert(mesh.clone(), format!("mesh {mesh}").into_bytes());
    }
    let _m20 = fake_module(&transport, &channels, "", files).await;
    let options = Options {
        fetch_referenced_files: true,
        ..Options::default()
    };
    let usds = HardwareUsds::new(transport, channels, "", options).expect("a fetcher");
    assert_eq!(usds.add_namespace("").await, Ok(Added::New));
    until(&usds, "the M20 and its 17 meshes", |usds| {
        usds.files("").len() == 17
    })
    .await;
    let composed = usds.composed().expect("a composition");
    assert_eq!(composed.root, "");
    assert!(composed.mounted.is_empty());
    assert_eq!(
        usds.files("")
            .get("meshes/base_link.usdc")
            .map(|data| data.to_vec()),
        Some(b"mesh meshes/base_link.usdc".to_vec())
    );
    assert!(usds.waiting().is_empty(), "{:?}", usds.waiting());
}

fn zenoh_channels(test: &str) -> HardwareFileChannels {
    HardwareFileChannels::zenoh(&format!(
        "dimos-domains/usd_fetch_{test}_{}/",
        std::process::id()
    ))
    .expect("a valid key prefix")
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn parts_are_fetched_and_composed_in_memory() {
    parts_are_fetched_and_composed(Arc::new(Loopback::default()), HardwareFileChannels::lcm())
        .await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn the_m20_is_fetched_in_memory() {
    the_m20_and_its_meshes_are_fetched_when_asked(
        Arc::new(Loopback::default()),
        HardwareFileChannels::lcm(),
    )
    .await;
}

// One session per transport for both scenarios: two zenoh sessions in one process find each other and take seconds to close.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn parts_and_the_m20_are_fetched_over_zenoh() {
    let transport = Arc::new(ZenohTransport::new().await.expect("a zenoh session"));
    parts_are_fetched_and_composed(transport.clone(), zenoh_channels("parts")).await;
    the_m20_and_its_meshes_are_fetched_when_asked(transport, zenoh_channels("m20")).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn parts_and_the_m20_are_fetched_over_lcm() {
    let transport = Arc::new(LcmTransport::new().await.expect("an lcm socket"));
    parts_are_fetched_and_composed(transport.clone(), HardwareFileChannels::lcm()).await;
    the_m20_and_its_meshes_are_fetched_when_asked(transport, HardwareFileChannels::lcm()).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_namespace_outside_the_base_is_refused_without_subscribing_anything() {
    let transport = Arc::new(Loopback::default());
    let channels = HardwareFileChannels::lcm();
    let usds = HardwareUsds::new(
        transport.clone(),
        channels.clone(),
        "robot",
        Options::default(),
    )
    .expect("a fetcher");
    for outside in ["other", "robotics", "", "other/robot"] {
        assert_eq!(
            usds.add_namespace(outside).await,
            Err(FetchError::OutsideBase {
                namespace: outside.to_string(),
                base: "robot".to_string()
            })
        );
    }
    assert!(matches!(
        usds.add_namespace("robot//arm").await,
        Err(FetchError::InvalidNamespace { .. })
    ));
    // Frames outside the base, or whose prefixes are no prim names, add nothing.
    assert_eq!(usds.add_frame("other/arm/link").await, Ok(Vec::new()));
    assert_eq!(usds.add_frame("odom").await, Ok(Vec::new()));
    assert!(usds.namespaces().is_empty());
    assert!(transport.subscribers.lock().expect("unpoisoned").is_empty());
    assert_eq!(usds.add_namespace("robot/arm").await, Ok(Added::New));
    let subscribed: Vec<String> = transport
        .subscribers
        .lock()
        .expect("unpoisoned")
        .keys()
        .cloned()
        .collect();
    assert_eq!(subscribed, [channels.response_channel("robot/arm")]);
    // The asker re-asks every reask_interval, so it may have asked more than once by now.
    let published_now =
        |transport: &Loopback| transport.published.lock().expect("unpoisoned").clone();
    // Notify keeps a wake that lands before the wait, so this ends on the first publish.
    while published_now(&transport).is_empty() {
        transport.publish_happened.notified().await;
    }
    let published = published_now(&transport);
    assert!(
        published
            .iter()
            .all(|channel| *channel == channels.request_channel("robot/arm")),
        "{published:?}"
    );
}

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

//! A tf module run from its launch line: its fields, its handler and its checks.

use std::io;
use std::sync::Arc;
use std::time::Duration;

use dimos_module::serde_json::json;
use dimos_module::time::now_secs;
use dimos_module::transport::Dispatch;
use dimos_module::{run_until, Module, Output, Transport};
use dimos_tf::nalgebra::Isometry3;
use dimos_tf::{to_stamped, Frames, Tf, TfModule, Transform};
use lcm_msgs::tf2_msgs::TFMessage;
use tokio::sync::{mpsc, watch};

const LIMIT: Duration = Duration::from_secs(10);

struct Report(String);

fn encode_report(report: &Report) -> Vec<u8> {
    report.0.clone().into_bytes()
}

#[derive(Module)]
#[module(traits(TfModule))]
struct Odom {
    #[from_builder(handler = handle_tf)]
    tf: Tf,
    #[from_builder]
    lookups: Tf,
    #[from_builder]
    frames: Frames,
    #[output(encode = encode_report)]
    report: Output<Report>,
}

impl Odom {
    /// Reports the frame it was sent, whether its other tf field sees it, and whether a declared and an undeclared edge publish.
    async fn handle_tf(&mut self, transforms: Vec<Transform>) {
        let body = &self.frames["body"];
        let seen = transforms[0].child.clone();
        let shared = self.lookups.get_latest("world", body).is_some();
        let edge = |child: &str| Transform::new("world", child, now_secs(), Isometry3::identity());
        let declared = self.tf.publish(&[edge(body)]).await.is_ok();
        let stray = self.tf.publish(&[edge("go2/lidar")]).await.is_ok();
        self.report
            .publish(&Report(format!("{seen} {shared} {declared} {stray}")))
            .await
            .expect("the report is queued");
    }
}

/// Hands each subscription and each publish to the test.
struct Recording {
    subscribed: mpsc::UnboundedSender<(String, Dispatch)>,
    published: mpsc::UnboundedSender<(String, Vec<u8>)>,
}

impl Transport for Recording {
    async fn publish(&self, channel: &str, data: Vec<u8>) -> io::Result<()> {
        self.published
            .send((channel.to_string(), data))
            .map_err(|_| io::Error::other("the test stopped listening"))
    }

    async fn subscribe(&self, channel: &str, on_msg: Dispatch) -> io::Result<()> {
        self.subscribed
            .send((channel.to_string(), on_msg))
            .map_err(|_| io::Error::other("the test stopped listening"))
    }
}

/// A tf module that only reads its frame ids.
#[derive(Module)]
#[module(traits(TfModule))]
struct Stamper {
    #[from_builder]
    _frames: Frames,
}

/// A running module, with what it subscribes to and publishes.
struct Running {
    subscriptions: mpsc::UnboundedReceiver<(String, Dispatch)>,
    publishes: mpsc::UnboundedReceiver<(String, Vec<u8>)>,
    stop: watch::Sender<bool>,
    module: tokio::task::JoinHandle<io::Result<()>>,
}

impl Running {
    /// Launch `M` as a tf module on a tf topic and `topics`.
    fn launch<M: Module<Config: Send>>(topics: &[(&str, &str)]) -> Self {
        let mut launch = json!({
            "topics": {"tf": "/robot/tf"},
            "config": null,
            "traits": ["tf"],
            "tf": {
                "frames": {"world": "world", "body": "go2/base_link"},
                "edges": [["world", "go2/base_link"]],
                "skip_tf_checks": false,
            },
        });
        for (port, topic) in topics {
            launch["topics"][port] = json!(topic);
        }
        let (subscribed, subscriptions) = mpsc::unbounded_channel();
        let (published, publishes) = mpsc::unbounded_channel();
        let transport = Arc::new(Recording {
            subscribed,
            published,
        });
        let (stop, shutdown) = watch::channel(false);
        Self {
            subscriptions,
            publishes,
            stop,
            module: tokio::spawn(run_until::<M, Recording>(transport, launch, shutdown)),
        }
    }

    /// The module's subscription, which is on the tf topic.
    async fn tf_route(&mut self) -> Dispatch {
        let (channel, route) = tokio::time::timeout(LIMIT, self.subscriptions.recv())
            .await
            .expect("the module subscribes")
            .expect("the module is running");
        assert_eq!(channel, "/robot/tf");
        route
    }

    async fn stop(self) {
        self.stop.send(true).expect("the module is running");
        self.module
            .await
            .expect("the module does not panic")
            .expect("a clean stop");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_tf_module_gets_its_frames_its_messages_and_its_checks() {
    let mut odom = Running::launch::<Odom>(&[("report", "/report")]);
    let tf_route = odom.tf_route().await;
    let body = Transform::new("world", "go2/base_link", now_secs(), Isometry3::identity());
    tf_route.deliver(
        &TFMessage {
            transforms: vec![to_stamped(&body)],
        }
        .encode(),
    );

    // The two go out on separate publish queues, so they arrive in either order.
    let (mut report, mut edges) = (None, None);
    while report.is_none() || edges.is_none() {
        let (channel, data) = tokio::time::timeout(LIMIT, odom.publishes.recv())
            .await
            .expect("the handler reports and publishes")
            .expect("the module is running");
        match channel.as_str() {
            "/robot/tf" => {
                let msg = TFMessage::decode(&data).expect("a tf message");
                let published = msg.transforms.into_iter();
                edges = Some(
                    published
                        .map(|t| (t.header.frame_id, t.child_frame_id))
                        .collect::<Vec<_>>(),
                );
            }
            "/report" => report = Some(String::from_utf8(data).expect("a utf8 report")),
            other => panic!("published on {other}"),
        }
    }
    assert_eq!(report.as_deref(), Some("go2/base_link true true false"));
    let declared = ("world".to_string(), "go2/base_link".to_string());
    assert_eq!(edges, Some(vec![declared]));
    // Both tf fields and the trait share the one subscription.
    assert!(odom.subscriptions.try_recv().is_err());
    odom.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_tf_module_without_a_tf_field_still_takes_the_tf_port() {
    let mut stamper = Running::launch::<Stamper>(&[]);
    stamper.tf_route().await;
    stamper.stop().await;
}

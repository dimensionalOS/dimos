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

//! A connection of its own for the hardware file topics, whose names are only known once tf
//! names the namespaces: a module's ports are fixed when it is built.

use std::io;

use dimos_module::transport::Dispatch;
use dimos_module::{LcmTransport, SharedTransport, Transport};
use serde::Deserialize;

/// The zenoh session python describes on the launch line (ZenohConfig.to_wire).
#[derive(Deserialize)]
struct Session {
    mode: String,
    connect: Vec<String>,
    multicast: bool,
    scout_addr: String,
    gossip: bool,
    interface: String,
    connect_timeout_ms: u64,
}

struct Zenoh(zenoh::Session);

impl Transport for Zenoh {
    async fn publish(&self, channel: &str, data: Vec<u8>) -> io::Result<()> {
        self.0
            .put(channel.trim_start_matches('/'), data)
            .await
            .map_err(io::Error::other)
    }

    async fn subscribe(&self, channel: &str, on_msg: Dispatch) -> io::Result<()> {
        self.0
            .declare_subscriber(channel.trim_start_matches('/').to_string())
            .callback(move |sample| on_msg.deliver(&sample.payload().to_bytes()))
            .background()
            .await
            .map_err(io::Error::other)
    }
}

/// The transport DIMOS_TRANSPORT names, opened again: zenoh on `session` (listening where zenoh picks,
/// since the module's own session may hold the configured port), LCM on its environment.
pub async fn open(session: &serde_json::Value) -> io::Result<SharedTransport> {
    if std::env::var("DIMOS_TRANSPORT").as_deref() != Ok("zenoh") {
        return Ok(SharedTransport::new(LcmTransport::new().await?));
    }
    let mut config = zenoh::Config::default();
    if session.as_object().is_some_and(|fields| !fields.is_empty()) {
        let session: Session = serde_json::from_value(session.clone()).map_err(|e| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                format!("hardware_file_session: {e}"),
            )
        })?;
        let mut inserts = vec![
            ("mode", text(&session.mode)),
            ("scouting/multicast/enabled", text(&session.multicast)),
            ("scouting/multicast/interface", text(&session.interface)),
            ("scouting/gossip/enabled", text(&session.gossip)),
        ];
        if !session.scout_addr.is_empty() {
            inserts.push(("scouting/multicast/address", text(&session.scout_addr)));
        }
        if !session.connect.is_empty() {
            inserts.push(("connect/endpoints", text(&session.connect)));
        }
        if session.connect_timeout_ms > 0 {
            inserts.push(("connect/timeout_ms", text(&session.connect_timeout_ms)));
        }
        for (key, value) in inserts {
            config.insert_json5(key, &value).map_err(io::Error::other)?;
        }
    }
    let session = zenoh::open(config).await.map_err(io::Error::other)?;
    Ok(SharedTransport::new(Zenoh(session)))
}

/// A value as the JSON text zenoh's config setter takes.
fn text<T: serde::Serialize>(value: &T) -> String {
    serde_json::to_string(value).expect("session settings are JSON")
}

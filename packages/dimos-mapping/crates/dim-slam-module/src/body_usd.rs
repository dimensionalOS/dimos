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

//! The body mask's robot USD: every hardware module's at or below this namespace, found via tf, over zenoh.

use std::collections::HashSet;
use std::sync::Arc;

use dimos_module::lcm_msgs::tf2_msgs::TFMessage;
use serde::{Deserialize, Serialize};
use usd_hardware_compose::{HardwareUsds, Options};
use zenoh::pubsub::Subscriber;
use zenoh::Session;

/// The session settings python's `to_wire` sends (the launch line's own `session`).
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SessionSettings {
    mode: String,
    connect: Vec<String>,
    listen: Vec<String>,
    multicast: bool,
    scout_addr: String,
    gossip: bool,
    interface: String,
    connect_timeout_ms: u64,
    /// zenoh shared memory, as the module's own session has it (absent: zenoh's default, on)
    #[serde(default = "shm_default")]
    shm: bool,
}

fn shm_default() -> bool {
    true
}

impl SessionSettings {
    /// These settings as a zenoh config, as dimos-module opens its own session from them.
    fn zenoh_config(&self) -> Result<zenoh::Config, String> {
        let mut inserts = vec![
            ("mode", json_text(&self.mode)),
            ("scouting/multicast/enabled", json_text(&self.multicast)),
            ("scouting/multicast/interface", json_text(&self.interface)),
            ("scouting/gossip/enabled", json_text(&self.gossip)),
        ];
        if !self.scout_addr.is_empty() {
            inserts.push(("scouting/multicast/address", json_text(&self.scout_addr)));
        }
        if !self.connect.is_empty() {
            inserts.push(("connect/endpoints", json_text(&self.connect)));
        }
        if !self.listen.is_empty() {
            inserts.push(("listen/endpoints", json_text(&self.listen)));
        }
        inserts.push(("transport/shared_memory/enabled", json_text(&self.shm)));
        // the session opens while no router is up yet and connects once one is, instead of failing for good
        inserts.push(("connect/exit_on_failure", json_text(&false)));
        if self.connect_timeout_ms > 0 {
            inserts.push(("connect/timeout_ms", json_text(&self.connect_timeout_ms)));
        }
        let mut config = zenoh::Config::default();
        for (key, value) in inserts {
            config
                .insert_json5(key, &value)
                .map_err(|error| format!("zenoh setting {key}={value}: {error}"))?;
        }
        Ok(config)
    }
}

/// A value as the JSON text zenoh's config setter takes.
fn json_text<T: serde::Serialize>(value: &T) -> String {
    serde_json::to_string(value).unwrap_or_default()
}

/// The fetcher and what keeps it fed: its session and the tf subscriptions that reveal namespaces.
pub struct BodyUsds {
    pub usds: Arc<HardwareUsds>,
    _session: Session,
    _tf: Vec<Subscriber<()>>,
}

impl BodyUsds {
    /// Opens a session, fetches `namespace`'s USD, and adds each namespace a tf frame sits under (at or below it).
    pub async fn start(
        settings: &SessionSettings,
        key_prefix: &str,
        namespace: &str,
    ) -> Result<BodyUsds, String> {
        let config = settings.zenoh_config()?;
        let session = zenoh::open(config)
            .await
            .map_err(|error| format!("zenoh session: {error}"))?;
        let options = Options {
            // this module's own namespace is the robot it sits in: the one unmounted part
            root_namespace: Some(namespace.to_string()),
            ..Options::default()
        };
        let usds = Arc::new(
            HardwareUsds::new(session.clone(), key_prefix, namespace, options)
                .map_err(|error| error.to_string())?,
        );
        usds.add_namespace(namespace)
            .await
            .map_err(|error| error.to_string())?;
        let (found, mut namespaces) = tokio::sync::mpsc::unbounded_channel::<String>();
        let mut subscribers = Vec::new();
        for stream in ["tf", "tf_static"] {
            let found = found.clone();
            let base = namespace.to_string();
            let mut seen_frames = HashSet::new();
            let subscriber = session
                .declare_subscriber(format!("{key_prefix}{stream}/{}", TFMessage::NAME))
                .callback_mut(move |sample| {
                    let Ok(message) = TFMessage::decode(&sample.payload().to_bytes()) else {
                        return;
                    };
                    for transform in message.transforms {
                        for frame in [transform.header.frame_id, transform.child_frame_id] {
                            if seen_frames.insert(frame.clone()) {
                                for namespace in frame_namespaces(&frame, &base) {
                                    // only fails once the fetcher is gone, when nothing wants it
                                    let _ = found.send(namespace);
                                }
                            }
                        }
                    }
                })
                .await
                .map_err(|error| format!("tf subscription: {error}"))?;
            subscribers.push(subscriber);
        }
        let adder = Arc::downgrade(&usds);
        tokio::spawn(async move {
            while let Some(namespace) = namespaces.recv().await {
                let Some(usds) = adder.upgrade() else {
                    return;
                };
                if let Err(error) = usds.add_namespace(&namespace).await {
                    tracing::warn!(%namespace, %error, "body mask: namespace not fetched");
                }
            }
        });
        Ok(BodyUsds {
            usds,
            _session: session,
            _tf: subscribers,
        })
    }
}

/// The namespaces a tf frame sits under (every '/'-prefix but the frame itself), kept to `base` and below.
fn frame_namespaces(frame: &str, base: &str) -> Vec<String> {
    let frame = frame.trim_start_matches('/');
    let mut out = Vec::new();
    for (index, _) in frame.match_indices('/') {
        let namespace = &frame[..index];
        let under_base = base.is_empty()
            || namespace == base
            || namespace
                .strip_prefix(base)
                .is_some_and(|rest| rest.starts_with('/'));
        if under_base && !namespace.is_empty() {
            out.push(namespace.to_string());
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_namespaces_are_its_prefixes_under_the_base() {
        assert_eq!(
            frame_namespaces("alfred/left_arm/link1", ""),
            ["alfred", "alfred/left_arm"]
        );
        assert_eq!(
            frame_namespaces("alfred/left_arm/link1", "alfred"),
            ["alfred", "alfred/left_arm"]
        );
        assert!(frame_namespaces("base_link", "").is_empty());
        assert!(frame_namespaces("other/link", "alfred").is_empty());
        assert!(frame_namespaces("alfredo/link", "alfred").is_empty());
    }

    #[test]
    fn session_settings_become_a_zenoh_config() {
        let settings: SessionSettings = serde_json::from_value(serde_json::json!({
            "mode": "client", "connect": ["tcp/127.0.0.1:7447"], "listen": [], "multicast": false,
            "scout_addr": "", "gossip": false, "interface": "auto", "connect_timeout_ms": 1000,
        }))
        .unwrap();
        let config = settings.zenoh_config().unwrap();
        assert_eq!(config.get_json("mode").unwrap(), r#""client""#);
        assert_eq!(
            config.get_json("connect/endpoints").unwrap(),
            r#"["tcp/127.0.0.1:7447"]"#
        );
        // a client session with no router up yet still opens, and connects once one is
        assert_eq!(config.get_json("connect/exit_on_failure").unwrap(), "false");
        // shared memory follows the launch's shm, sent only when off
        assert_eq!(
            config.get_json("transport/shared_memory/enabled").unwrap(),
            "true"
        );
        let off: SessionSettings = serde_json::from_value(serde_json::json!({
            "mode": "client", "connect": [], "listen": [], "multicast": false,
            "scout_addr": "", "gossip": false, "interface": "auto", "connect_timeout_ms": 0, "shm": false,
        }))
        .unwrap();
        assert_eq!(
            off.zenoh_config()
                .unwrap()
                .get_json("transport/shared_memory/enabled")
                .unwrap(),
            "false"
        );
    }
}

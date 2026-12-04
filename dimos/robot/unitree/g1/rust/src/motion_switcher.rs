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

//! The motion switcher: selects or releases the vendor controller, rechecking every `recheck` until it holds.

use std::time::Duration;

use serde_json::json;
use tokio::time::Instant;
use tracing::{info, warn};

use crate::dds::Dds;
use crate::rpc::ServiceClient;
use crate::wire::Response;

const SERVICE: &str = "motion_switcher";
const CHECK_MODE: i64 = 1001;
const SELECT_MODE: i64 = 1002;
const RELEASE_MODE: i64 = 1003;

/// `field` of a service's JSON reply.
pub fn json_field(data: &str, field: &str) -> Option<serde_json::Value> {
    serde_json::from_str::<serde_json::Value>(data)
        .ok()?
        .get(field)
        .cloned()
}

pub struct MotionSwitcher {
    pub client: ServiceClient,
    /// The mode to be in; None is released (no vendor controller).
    wanted: Option<String>,
    recheck: Duration,
    /// When to send the next CheckMode, while not yet in the wanted mode.
    pub next_check: Option<Instant>,
    ready: bool,
}

impl MotionSwitcher {
    pub fn open(dds: &Dds, wanted: Option<String>, recheck: Duration) -> Result<Self, String> {
        let mut switcher = Self {
            client: ServiceClient::open(dds, SERVICE)?,
            wanted,
            recheck,
            next_check: None,
            ready: false,
        };
        switcher.check();
        Ok(switcher)
    }

    /// Whether the robot reported the wanted mode.
    pub fn ready(&self) -> bool {
        self.ready
    }

    /// Asks for the mode, again after `recheck` unless the robot answers in the wanted mode.
    pub fn check(&mut self) {
        self.next_check = Some(Instant::now() + self.recheck);
        self.client.query(CHECK_MODE, "{}".into());
    }

    pub fn on_response(&mut self, response: Response) {
        let Some(reply) = self.client.accept(response) else {
            return;
        };
        if reply.code != 0 {
            warn!(
                api_id = reply.api_id,
                code = reply.code,
                "the motion switcher refused a request"
            );
            self.next_check = Some(Instant::now() + self.recheck);
            return;
        }
        match reply.api_id {
            CHECK_MODE => {
                let mode = json_field(&reply.data, "name")
                    .and_then(|name| name.as_str().map(String::from))
                    .unwrap_or_default();
                self.on_mode(&mode);
            }
            _ => self.next_check = Some(Instant::now() + self.recheck),
        }
    }

    fn on_mode(&mut self, mode: &str) {
        let in_wanted = match &self.wanted {
            Some(wanted) => mode == wanted,
            None => mode.is_empty(),
        };
        if in_wanted {
            self.next_check = None;
            if !self.ready {
                info!(mode, "motion switcher in the wanted mode");
            }
            self.ready = true;
            return;
        }
        self.ready = false;
        match &self.wanted {
            Some(wanted) => {
                info!(from = mode, to = %wanted, "selecting the vendor controller");
                self.client
                    .command(SELECT_MODE, json!({ "name": wanted }).to_string(), true);
            }
            None => {
                info!(from = mode, "releasing the vendor controller");
                self.client.command(RELEASE_MODE, "{}".into(), true);
            }
        }
    }
}

/// Sleeps until `at`, or forever without one (a select! branch that never fires).
pub async fn until(at: Option<Instant>) {
    match at {
        Some(at) => tokio::time::sleep_until(at).await,
        None => std::future::pending().await,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_the_mode_name() {
        let data = r#"{"form": "0", "name": "ai"}"#;
        assert_eq!(json_field(data, "name"), Some(json!("ai")));
        assert_eq!(json_field("not json", "name"), None);
    }
}

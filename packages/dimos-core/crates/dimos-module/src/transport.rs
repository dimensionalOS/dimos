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

use std::future::Future;
use std::io;
use std::sync::Arc;

use tokio::sync::mpsc;

use crate::rpc::{RpcAddress, RpcCall};

/// Per-channel delivery handed to a transport on `subscribe`. The transport
/// calls it with each message's raw payload. Decode and routing happen inside.
pub trait Deliver: Send + Sync {
    /// Blocks the calling thread while an input is full.
    fn deliver(&self, data: &[u8]);
    /// Never blocks. Returns false when a full input dropped the message.
    fn try_deliver(&self, data: &[u8]) -> bool;
}

pub type Dispatch = Arc<dyn Deliver>;

/// A plain callback is a delivery that never stalls.
impl<F: Fn(&[u8]) + Send + Sync> Deliver for F {
    fn deliver(&self, data: &[u8]) {
        self(data)
    }

    fn try_deliver(&self, data: &[u8]) -> bool {
        self(data);
        true
    }
}

/// Abstraction over the message transport used by a native module.
///
/// New transport protocols should implement this trait.
/// `NativeModule` is generic over any transport
pub trait Transport: Send + Sync + 'static {
    /// Send `data` on `channel`.
    fn publish(&self, channel: &str, data: Vec<u8>) -> impl Future<Output = io::Result<()>> + Send;
    /// Publish an announcement. Transports with history retain the last announcement on this channel.
    fn publish_latched(
        &self,
        channel: &str,
        data: Vec<u8>,
    ) -> impl Future<Output = io::Result<()>> + Send {
        self.publish(channel, data)
    }
    /// Send one message on `channel` once a subscriber can hear it; the default is a plain publish.
    fn publish_once_heard(
        &self,
        channel: &str,
        data: Vec<u8>,
    ) -> impl Future<Output = io::Result<()>> + Send {
        self.publish(channel, data)
    }
    /// Deliver each message on `channel` to `on_msg`.
    fn subscribe(
        &self,
        channel: &str,
        on_msg: Dispatch,
    ) -> impl Future<Output = io::Result<()>> + Send;

    /// Apply the per-channel publisher QoS the coordinator sends. The value is
    /// the `qos` object from the stdin config, or null when absent. Transports
    /// without per-topic QoS ignore it.
    fn set_publisher_qos(&self, _qos: &serde_json::Value) {}

    /// Queue calls to the rpc at `address` on `inbox`; the default speaks python's pubsub rpc envelope.
    fn serve_rpc(
        self: Arc<Self>,
        address: RpcAddress,
        method: String,
        inbox: mpsc::UnboundedSender<RpcCall>,
    ) -> impl Future<Output = io::Result<()>> + Send
    where
        Self: Sized,
    {
        crate::rpc::serve_over_pubsub(self, address, method, inbox)
    }
}

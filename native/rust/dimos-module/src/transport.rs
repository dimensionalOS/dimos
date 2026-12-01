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
use std::pin::Pin;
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

type BoxFuture<'a, T> = Pin<Box<dyn Future<Output = T> + Send + 'a>>;

/// Object-safe view of [`Transport`]. `Transport` returns `impl Future`, so it
/// can't be made into a trait object. A baked host needs exactly that, because
/// its modules are monomorphized one by one but share a single session.
pub(crate) trait DynTransport: Send + Sync + 'static {
    fn publish_dyn<'a>(&'a self, channel: &'a str, data: Vec<u8>) -> BoxFuture<'a, io::Result<()>>;
    fn publish_once_heard_dyn<'a>(
        &'a self,
        channel: &'a str,
        data: Vec<u8>,
    ) -> BoxFuture<'a, io::Result<()>>;
    fn subscribe_dyn<'a>(
        &'a self,
        channel: &'a str,
        on_msg: Dispatch,
    ) -> BoxFuture<'a, io::Result<()>>;
    fn set_publisher_qos_dyn(&self, qos: &serde_json::Value);
    fn serve_rpc_dyn(
        self: Arc<Self>,
        address: RpcAddress,
        method: String,
        inbox: mpsc::UnboundedSender<RpcCall>,
    ) -> BoxFuture<'static, io::Result<()>>;
}

impl<T: Transport> DynTransport for T {
    fn publish_dyn<'a>(&'a self, channel: &'a str, data: Vec<u8>) -> BoxFuture<'a, io::Result<()>> {
        Box::pin(self.publish(channel, data))
    }

    fn publish_once_heard_dyn<'a>(
        &'a self,
        channel: &'a str,
        data: Vec<u8>,
    ) -> BoxFuture<'a, io::Result<()>> {
        Box::pin(self.publish_once_heard(channel, data))
    }

    fn subscribe_dyn<'a>(
        &'a self,
        channel: &'a str,
        on_msg: Dispatch,
    ) -> BoxFuture<'a, io::Result<()>> {
        Box::pin(self.subscribe(channel, on_msg))
    }

    fn set_publisher_qos_dyn(&self, qos: &serde_json::Value) {
        self.set_publisher_qos(qos)
    }

    fn serve_rpc_dyn(
        self: Arc<Self>,
        address: RpcAddress,
        method: String,
        inbox: mpsc::UnboundedSender<RpcCall>,
    ) -> BoxFuture<'static, io::Result<()>> {
        Box::pin(self.serve_rpc(address, method, inbox))
    }
}

/// A cloneable handle to a type-erased transport that is itself a [`Transport`],
/// so `run_module_core::<M, SharedTransport>` is one concrete instantiation
/// whatever the host was opened with.
#[derive(Clone)]
pub struct SharedTransport(Arc<dyn DynTransport>);

impl SharedTransport {
    pub fn new<T: Transport>(transport: T) -> Self {
        Self(Arc::new(transport))
    }
}

impl Transport for SharedTransport {
    async fn publish(&self, channel: &str, data: Vec<u8>) -> io::Result<()> {
        self.0.publish_dyn(channel, data).await
    }

    async fn publish_once_heard(&self, channel: &str, data: Vec<u8>) -> io::Result<()> {
        self.0.publish_once_heard_dyn(channel, data).await
    }

    async fn subscribe(&self, channel: &str, on_msg: Dispatch) -> io::Result<()> {
        self.0.subscribe_dyn(channel, on_msg).await
    }

    fn set_publisher_qos(&self, qos: &serde_json::Value) {
        self.0.set_publisher_qos_dyn(qos)
    }

    async fn serve_rpc(
        self: Arc<Self>,
        address: RpcAddress,
        method: String,
        inbox: mpsc::UnboundedSender<RpcCall>,
    ) -> io::Result<()> {
        Arc::clone(&self.0)
            .serve_rpc_dyn(address, method, inbox)
            .await
    }
}

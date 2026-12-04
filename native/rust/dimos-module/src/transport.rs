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
}

type BoxedIo<'a> = std::pin::Pin<Box<dyn Future<Output = io::Result<()>> + Send + 'a>>;

// The object-safe face of a Transport, so a handle can hold whichever one the module runs on.
trait ErasedTransport: Send + Sync {
    fn publish<'a>(&'a self, channel: &'a str, data: Vec<u8>) -> BoxedIo<'a>;
    fn subscribe<'a>(&'a self, channel: &'a str, on_msg: Dispatch) -> BoxedIo<'a>;
}

impl<T: Transport> ErasedTransport for T {
    fn publish<'a>(&'a self, channel: &'a str, data: Vec<u8>) -> BoxedIo<'a> {
        Box::pin(Transport::publish(self, channel, data))
    }

    fn subscribe<'a>(&'a self, channel: &'a str, on_msg: Dispatch) -> BoxedIo<'a> {
        Box::pin(Transport::subscribe(self, channel, on_msg))
    }
}

/// The transport the module runs on, handed out at build time and connected before `setup`; until then each call is a `NotConnected` error.
#[derive(Clone, Default)]
pub struct ModuleTransport {
    running: Arc<std::sync::OnceLock<Arc<dyn ErasedTransport>>>,
}

impl ModuleTransport {
    /// Connect every clone of this handle to `transport`; only the first call takes effect.
    pub(crate) fn connect<T: Transport>(&self, transport: Arc<T>) {
        if self.running.set(transport).is_err() {
            tracing::warn!("the module's transport was already connected; keeping the first");
        }
    }

    fn running(&self) -> io::Result<&Arc<dyn ErasedTransport>> {
        self.running.get().ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::NotConnected,
                "the module's transport is connected only after build, before setup",
            )
        })
    }
}

impl Transport for ModuleTransport {
    async fn publish(&self, channel: &str, data: Vec<u8>) -> io::Result<()> {
        self.running()?.publish(channel, data).await
    }

    async fn subscribe(&self, channel: &str, on_msg: Dispatch) -> io::Result<()> {
        self.running()?.subscribe(channel, on_msg).await
    }
}

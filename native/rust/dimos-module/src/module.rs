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

use std::collections::{BTreeSet, HashMap};
use std::fmt::Debug;
use std::io;
use std::sync::Arc;
use tokio::io::{AsyncBufReadExt, BufReader};
use tokio::sync::{mpsc, watch};
use tracing::{error, info};
use tracing_subscriber::EnvFilter;

use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use validator::Validate;

use crate::transport::{Deliver, Dispatch, ModuleTransport, Transport};

/// Marker trait for a config checked by `#[native_config]`: every field required,
/// no Rust-side defaults, no unknown fields. Implemented only by the macro.
pub trait NativeConfig {}

/// Trait required by `Module::Config`s to ensure that configurations are
/// validated correctly.
pub trait ModuleConfig: DeserializeOwned + Serialize + Debug + Validate + NativeConfig {}
impl<T: DeserializeOwned + Serialize + Debug + Validate + NativeConfig> ModuleConfig for T {}

/// Default config type used by `#[derive(Module)]` when no `#[config]` field
/// is used. Just a stand in for modules that don't use configurations.
#[derive(Debug, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct NoConfig;

impl NativeConfig for NoConfig {}

impl Validate for NoConfig {
    fn validate(&self) -> Result<(), validator::ValidationErrors> {
        Ok(())
    }
}

pub(crate) fn init_tracing() {
    let filter = EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info"));
    let _ = tracing_subscriber::fmt()
        .json()
        .with_writer(std::io::stderr)
        .with_env_filter(filter)
        .try_init();
}

// Only absorbs jitter between the transport and the handler. A full buffer
// blocks the transport so congestion reaches the publisher's QoS.
pub(crate) const INPUT_BUFFER_LEN: usize = 8;
// One, so a slow transport blocks the publisher instead of queueing stale messages.
const PUBLISH_CHANNEL_CAPACITY: usize = 1;

// Each input() call produces a TypedRoute that decodes its message type
// and forwards it to the right Input's channel.
pub(crate) trait Route: Send + Sync {
    /// Blocks the calling thread while the input's buffer is full.
    fn dispatch(&self, data: &[u8]);

    /// Never blocks. Returns false when a full buffer dropped the message.
    /// The default is for routes whose dispatch never blocks.
    fn try_dispatch(&self, data: &[u8]) -> bool {
        self.dispatch(data);
        true
    }
}

struct TypedRoute<T: Send + 'static> {
    topic: String,
    decode: fn(&[u8]) -> io::Result<T>,
    sender: async_channel::Sender<T>,
}

impl<T: Send + 'static> TypedRoute<T> {
    fn parse(&self, data: &[u8]) -> Option<T> {
        match (self.decode)(data) {
            Ok(msg) => Some(msg),
            Err(e) => {
                error!(topic = %self.topic, error = %e, "decode error");
                None
            }
        }
    }
}

impl<T: Send + 'static> Route for TypedRoute<T> {
    fn dispatch(&self, data: &[u8]) {
        if let Some(msg) = self.parse(data) {
            // A closed channel means the module is stopping.
            let _ = self.sender.send_blocking(msg);
        }
    }

    fn try_dispatch(&self, data: &[u8]) -> bool {
        let Some(msg) = self.parse(data) else {
            return true;
        };
        match self.sender.try_send(msg) {
            Err(async_channel::TrySendError::Full(_)) => false,
            Ok(()) | Err(async_channel::TrySendError::Closed(_)) => true,
        }
    }
}
pub struct Input<T> {
    pub topic: String,
    receiver: async_channel::Receiver<T>,
}

impl<T> Input<T> {
    pub async fn recv(&mut self) -> Option<T> {
        self.receiver.recv().await.ok()
    }
}

#[derive(Clone)]
pub struct Output<T> {
    pub topic: String,
    encode: fn(&T) -> Vec<u8>,
    sender: mpsc::Sender<Vec<u8>>,
}

impl<T> Output<T> {
    pub async fn publish(&self, msg: &T) -> io::Result<()> {
        publish_encoded(&self.sender, (self.encode)(msg)).await
    }
}

/// A port that publishes to and subscribes on the same topic.
///
/// The transports deliver a message back to its own sender, so an `Io` port
/// sees the whole topic including its own publishes.
pub struct Io<T> {
    pub topic: String,
    receiver: async_channel::Receiver<T>,
    encode: fn(&T) -> Vec<u8>,
    sender: mpsc::Sender<Vec<u8>>,
}

impl<T> Io<T> {
    pub async fn recv(&mut self) -> Option<T> {
        self.receiver.recv().await.ok()
    }

    pub async fn publish(&self, msg: &T) -> io::Result<()> {
        publish_encoded(&self.sender, (self.encode)(msg)).await
    }
}

pub(crate) async fn publish_encoded(
    sender: &mpsc::Sender<Vec<u8>>,
    data: Vec<u8>,
) -> io::Result<()> {
    sender
        .send(data)
        .await
        .map_err(|_| io::Error::new(io::ErrorKind::BrokenPipe, "background task gone"))
}

/// Extract `(topics, config)` from an already-parsed config object. `run`
/// parses the line once and also reads `qos` from it, so this takes the value.
fn parse_config_value<C: DeserializeOwned + Serialize>(
    json: &serde_json::Value,
) -> io::Result<(HashMap<String, String>, C)> {
    let mut topics = HashMap::new();
    if let Some(t) = json.get("topics").and_then(|v| v.as_object()) {
        for (port, topic) in t {
            if let Some(s) = topic.as_str() {
                topics.insert(port.clone(), s.to_string());
            }
        }
    }

    let config_value = json.get("config").ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::InvalidData,
            "missing 'config' field in stdin JSON: coordinator must always send a config object",
        )
    })?;

    let config: C = serde_json::from_value(config_value.clone()).map_err(|e| {
        io::Error::new(
            io::ErrorKind::InvalidData,
            format!("failed to deserialize config: {e}"),
        )
    })?;

    enforce_one_to_one(config_value, &config)?;

    Ok((topics, config))
}

/// Check the launch's `kind` (none, without a Python wrapper, is basic) against the module's own, and take its `tf` section.
fn parse_kind<M: Module>(json: &serde_json::Value) -> io::Result<Option<crate::tf::TfDecl>> {
    let invalid = |message: String| io::Error::new(io::ErrorKind::InvalidData, message);
    let launched = match json.get("kind") {
        None | Some(serde_json::Value::Null) => ModuleKind::Basic,
        Some(kind) => serde_json::from_value(kind.clone())
            .map_err(|e| invalid(format!("bad module kind {kind}: {e}")))?,
    };
    if launched != M::KIND {
        return Err(invalid(format!(
            "the Python wrapper launched a {launched:?} module, but the Rust module is {:?}; \
             match #[module(kind = ...)] to the wrapper's base class",
            M::KIND
        )));
    }
    if M::KIND == ModuleKind::Basic {
        return Ok(None);
    }
    let tf = json.get("tf").ok_or_else(|| {
        invalid(format!(
            "a {:?} module's launch has no 'tf' section",
            M::KIND
        ))
    })?;
    serde_json::from_value(tf.clone())
        .map(Some)
        .map_err(|e| invalid(format!("bad 'tf' section: {e}")))
}

#[cfg(feature = "usd")]
type HardwareLaunch = crate::hardware::HardwareLaunch;
#[cfg(not(feature = "usd"))]
type HardwareLaunch = std::convert::Infallible;

/// A hardware module's `hardware` section; only the `usd` feature can read its USD.
#[cfg(feature = "usd")]
fn parse_hardware<M: Module>(json: &serde_json::Value) -> io::Result<Option<HardwareLaunch>> {
    if M::KIND != ModuleKind::Hardware {
        return Ok(None);
    }
    let section = json.get("hardware").ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::InvalidData,
            "a hardware module's launch has no 'hardware' section",
        )
    })?;
    serde_json::from_value(section.clone())
        .map(Some)
        .map_err(|e| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                format!("bad 'hardware' section: {e}"),
            )
        })
}

/// Without the `usd` feature a hardware module cannot start, so its section is never read.
#[cfg(not(feature = "usd"))]
fn parse_hardware<M: Module>(_json: &serde_json::Value) -> io::Result<Option<HardwareLaunch>> {
    if M::KIND != ModuleKind::Hardware {
        return Ok(None);
    }
    Err(io::Error::new(
        io::ErrorKind::Unsupported,
        "a kind = hardware module needs dimos-module's `usd` feature",
    ))
}

fn object_keys(value: &serde_json::Value) -> BTreeSet<String> {
    value
        .as_object()
        .map(|m| m.keys().cloned().collect())
        .unwrap_or_default()
}

fn enforce_one_to_one<C: Serialize>(provided: &serde_json::Value, config: &C) -> io::Result<()> {
    let expected_value = serde_json::to_value(config).map_err(|e| {
        io::Error::new(
            io::ErrorKind::InvalidData,
            format!("failed to re-serialize config: {e}"),
        )
    })?;
    let provided_keys = object_keys(provided);
    let expected_keys = object_keys(&expected_value);
    if provided_keys == expected_keys {
        return Ok(());
    }
    let missing: Vec<&String> = expected_keys.difference(&provided_keys).collect();
    let unexpected: Vec<&String> = provided_keys.difference(&expected_keys).collect();
    Err(io::Error::new(
        io::ErrorKind::InvalidData,
        format!("config keys do not match struct fields: missing {missing:?}, unexpected {unexpected:?}"),
    ))
}

fn with_field(field: &str, message: String) -> String {
    if field == "__all__" {
        message
    } else {
        format!("{field}: {message}")
    }
}

fn format_validation_errors(errors: &validator::ValidationErrors) -> String {
    use validator::ValidationErrorsKind;
    let mut messages = Vec::new();
    for (field, kind) in errors.errors() {
        match kind {
            ValidationErrorsKind::Field(field_errs) => {
                for err in field_errs {
                    let label = err.message.as_deref().unwrap_or(err.code.as_ref());
                    let mut bounds: Vec<String> = err
                        .params
                        .iter()
                        .filter(|(k, _)| k.as_ref() != "value")
                        .map(|(k, v)| format!("{k}={v}"))
                        .collect();
                    bounds.sort();
                    let bounds_str = if bounds.is_empty() {
                        String::new()
                    } else {
                        format!(" ({})", bounds.join(", "))
                    };
                    let got = err
                        .params
                        .get("value")
                        .map(|v| format!(" got {v}"))
                        .unwrap_or_default();
                    messages.push(with_field(field, format!("{label}{bounds_str}{got}")));
                }
            }
            ValidationErrorsKind::Struct(nested) => {
                messages.push(with_field(field, format_validation_errors(nested)));
            }
            ValidationErrorsKind::List(list) => {
                for (idx, errs) in list {
                    messages.push(format!(
                        "{field}[{idx}]: {}",
                        format_validation_errors(errs)
                    ));
                }
            }
        }
    }
    messages.join("; ")
}

fn validate_config<C: Validate>(config: &C) -> io::Result<()> {
    config.validate().map_err(|errs| {
        io::Error::new(
            io::ErrorKind::InvalidData,
            format!(
                "config validation failed: {}",
                format_validation_errors(&errs)
            ),
        )
    })
}

pub trait Module: Sized + Send + 'static {
    type Config: ModuleConfig;

    /// The Python base that wraps it; `#[module(kind = ...)]` sets it, and launch refuses a mismatch.
    const KIND: ModuleKind = ModuleKind::Basic;

    fn build(builder: &mut Builder, config: Self::Config) -> Self;

    fn setup(&mut self) -> impl std::future::Future<Output = ()> + Send {
        async {}
    }

    fn handle(&mut self) -> impl std::future::Future<Output = ()> + Send;

    fn teardown(&mut self) -> impl std::future::Future<Output = ()> + Send {
        async {}
    }
}

/// Which Python base wraps the module; each kind gets more launch data than the one before it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ModuleKind {
    /// A plain `NativeModule`: topics and config.
    Basic,
    /// Also a `TfModule`: declared frames and edges, which its tf checks.
    Tf,
    /// Also a `HardwareModule`: a tf module that publishes its own hardware description.
    Hardware,
}

pub struct Builder {
    topics: HashMap<String, String>,
    // Every port the module asked for a topic, matched against topics after build.
    requested: BTreeSet<String>,
    routes: HashMap<String, Vec<Box<dyn Route>>>,
    // One publish queue per output channel, drained by its own worker.
    outputs: Vec<(String, mpsc::Receiver<Vec<u8>>)>,
    tf: Option<crate::tf::Tf>,
    // Only a tf or hardware module gets one.
    tf_decl: Option<crate::tf::TfDecl>,
    // Connected to the module's own transport once it runs, so helpers built here share its session.
    transport: ModuleTransport,
}

impl Builder {
    pub(crate) fn new(topics: HashMap<String, String>) -> Self {
        Self {
            topics,
            requested: BTreeSet::new(),
            routes: HashMap::new(),
            outputs: Vec::new(),
            tf: None,
            tf_decl: None,
            transport: ModuleTransport::default(),
        }
    }

    /// A handle to the transport this module runs on, usable from `setup` on.
    pub fn transport(&self) -> ModuleTransport {
        self.transport.clone()
    }

    /// A USD fetcher for `base_namespace` and below on the module's own transport (no second session); add namespaces from `setup` on.
    #[cfg(feature = "usd")]
    pub fn hardware_usds(
        &self,
        channels: crate::usd::HardwareFileChannels,
        base_namespace: &str,
        options: crate::usd::Options,
    ) -> Result<crate::usd::HardwareUsds<ModuleTransport>, crate::usd::FetchError> {
        crate::usd::HardwareUsds::new(
            Arc::new(self.transport()),
            channels,
            base_namespace,
            options,
        )
    }

    /// The module's frame ids by role. `#[frames]` calls this.
    pub fn frames(&self) -> crate::tf::Frames {
        crate::tf::Frames::new(
            self.tf_decl
                .as_ref()
                .map(|decl| decl.frames.clone())
                .unwrap_or_default(),
        )
    }

    fn topic_for(&mut self, port: &str) -> String {
        self.requested.insert(port.to_string());
        self.topics
            .get(port)
            .cloned()
            .unwrap_or_else(|| format!("/{port}"))
    }

    // A mismatch is dead wiring: an unclaimed topic reaches no port, and an
    // unsent one leaves the port on a fallback name nothing else publishes to.
    pub(crate) fn enforce_topics_match_ports(&self) -> io::Result<()> {
        let provided: BTreeSet<&String> = self.topics.keys().collect();
        let requested: BTreeSet<&String> = self.requested.iter().collect();
        if provided == requested {
            return Ok(());
        }
        let missing: Vec<&&String> = requested.difference(&provided).collect();
        let unexpected: Vec<&&String> = provided.difference(&requested).collect();
        Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!(
                "topics do not match module ports: missing {missing:?}, unexpected {unexpected:?}"
            ),
        ))
    }

    fn add_route<T: Send + 'static>(
        &mut self,
        topic: &str,
        decode: fn(&[u8]) -> io::Result<T>,
    ) -> async_channel::Receiver<T> {
        let (tx, rx) = async_channel::bounded(INPUT_BUFFER_LEN);
        self.routes
            .entry(topic.to_string())
            .or_default()
            .push(Box::new(TypedRoute {
                topic: topic.to_string(),
                decode,
                sender: tx,
            }));
        rx
    }

    fn add_publisher(&mut self, topic: &str) -> mpsc::Sender<Vec<u8>> {
        let (tx, rx) = mpsc::channel(PUBLISH_CHANNEL_CAPACITY);
        self.outputs.push((topic.to_string(), rx));
        tx
    }

    pub fn input<T: Send + 'static>(
        &mut self,
        port: &str,
        decode: fn(&[u8]) -> io::Result<T>,
    ) -> Input<T> {
        let topic = self.topic_for(port);
        let receiver = self.add_route(&topic, decode);
        Input { topic, receiver }
    }

    pub fn output<T>(&mut self, port: &str, encode: fn(&T) -> Vec<u8>) -> Output<T> {
        let topic = self.topic_for(port);
        let sender = self.add_publisher(&topic);
        Output {
            topic,
            encode,
            sender,
        }
    }

    /// A port that both subscribes and publishes on one topic.
    pub fn io<T: Send + 'static>(
        &mut self,
        port: &str,
        decode: fn(&[u8]) -> io::Result<T>,
        encode: fn(&T) -> Vec<u8>,
    ) -> Io<T> {
        let topic = self.topic_for(port);
        let receiver = self.add_route(&topic, decode);
        let sender = self.add_publisher(&topic);
        Io {
            topic,
            receiver,
            encode,
            sender,
        }
    }

    /// A handle that answers transform queries and publishes on the `tf` topic.
    ///
    /// The graph fills in the background as `tf` messages arrive. Repeated calls
    /// share one graph.
    pub fn tf(&mut self) -> crate::tf::Tf {
        self.tf_port(false)
    }

    /// The same handle, whose [`Tf::recv`](crate::tf::Tf::recv) yields each incoming message; `#[tf(handler = ...)]` calls this.
    pub fn tf_with_handler(&mut self) -> crate::tf::Tf {
        self.tf_port(true)
    }

    fn tf_port(&mut self, with_handler: bool) -> crate::tf::Tf {
        if self.tf.is_none() {
            let topic = self.topic_for("tf");
            let sender = self.add_publisher(&topic);
            let (tf, route) = crate::tf::tf_subscription(
                topic.clone(),
                crate::tf::DEFAULT_TF_WINDOW_SECS,
                sender,
                self.tf_decl.as_ref(),
            );
            self.routes.entry(topic).or_default().push(route);
            self.tf = Some(tf);
        }
        // On the shared handle, so port order cannot cost a handler its messages.
        let tf = self.tf.as_mut().expect("the handle was just built");
        if with_handler {
            tf.enable_handler();
        }
        tf.clone()
    }
}

/// Subscribe each channel on the transport, dispatching its messages to that
/// channel's routes.
pub(crate) async fn subscribe_routes<T: Transport>(
    transport: &T,
    routes: HashMap<String, Vec<Box<dyn Route>>>,
) -> io::Result<()> {
    for (channel, routes) in routes {
        let dispatch: Dispatch = Arc::new(TopicRoutes(routes));
        transport.subscribe(&channel, dispatch).await?;
    }
    Ok(())
}

/// Every route on one topic. A panicking route must not kill the delivery loop.
struct TopicRoutes(Vec<Box<dyn Route>>);

impl TopicRoutes {
    fn each(&self, mut dispatch: impl FnMut(&dyn Route) -> bool) -> bool {
        let mut accepted = true;
        for route in &self.0 {
            let outcome =
                std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| dispatch(route.as_ref())));
            match outcome {
                Ok(ok) => accepted &= ok,
                Err(_) => error!("dispatch handler panicked; message dropped"),
            }
        }
        accepted
    }
}

impl Deliver for TopicRoutes {
    fn deliver(&self, data: &[u8]) {
        self.each(|route| {
            route.dispatch(data);
            true
        });
    }

    fn try_deliver(&self, data: &[u8]) -> bool {
        self.each(|route| route.try_dispatch(data))
    }
}

/// Spawn one worker per output channel so they don't block each other
pub(crate) fn spawn_publish_tasks<T: Transport>(
    transport: Arc<T>,
    outputs: Vec<(String, mpsc::Receiver<Vec<u8>>)>,
) -> tokio::task::JoinSet<()> {
    let mut tasks = tokio::task::JoinSet::new();
    for (topic, mut rx) in outputs {
        let transport = Arc::clone(&transport);
        tasks.spawn(async move {
            while let Some(data) = rx.recv().await {
                if let Err(e) = transport.publish(&topic, data).await {
                    error!(topic = %topic, error = %e, "publish error");
                }
            }
        });
    }
    tasks
}

fn propagate_task_failure(name: &str, res: Result<(), tokio::task::JoinError>) {
    match res {
        Ok(()) => error!(task = name, "task exited unexpectedly"),
        Err(e) => {
            error!(task = name, "task panicked, propagating");
            std::panic::resume_unwind(e.into_panic());
        }
    }
}

/// Read the launch config the coordinator writes to stdin as one JSON line.
pub(crate) async fn read_launch_config() -> io::Result<serde_json::Value> {
    let mut line = String::new();
    BufReader::new(tokio::io::stdin())
        .read_line(&mut line)
        .await?;
    parse_launch_config(&line)
}

fn parse_launch_config(line: &str) -> io::Result<serde_json::Value> {
    serde_json::from_str(line.trim()).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}

pub async fn run<M, T>(transport: T, launch: serde_json::Value)
where
    M: Module,
    T: Transport,
{
    if let Err(e) = run_fallible::<M, T>(transport, launch).await {
        error!("{e}");
        std::process::exit(1);
    }
}

/// Build, wire and run one module over an already-open transport until it
/// finishes or `shutdown` flips.
async fn run_module_core<M, T>(
    transport: Arc<T>,
    topics: HashMap<String, String>,
    config: M::Config,
    tf_decl: Option<crate::tf::TfDecl>,
    hardware: Option<HardwareLaunch>,
    mut shutdown: watch::Receiver<bool>,
) -> io::Result<()>
where
    M: Module,
    T: Transport,
{
    let mut builder = Builder::new(topics);
    builder.tf_decl = tf_decl;
    let mut module = M::build(&mut builder, config);
    builder.transport.connect(Arc::clone(&transport));
    #[cfg(feature = "usd")]
    let hardware_ports = hardware
        .as_ref()
        .map(|_| crate::hardware::HardwarePorts::claim(&mut builder));
    builder.enforce_topics_match_ports()?;

    subscribe_routes(transport.as_ref(), builder.routes).await?;
    // Kept alive until teardown so the subscriptions stay live.
    let mut pub_tasks = spawn_publish_tasks(Arc::clone(&transport), builder.outputs);

    // A hardware module publishes its static tf and serves its files from here until teardown.
    #[cfg(feature = "usd")]
    let hardware_running = match (hardware, hardware_ports) {
        (Some(launch), Some(ports)) => Some(crate::hardware::start(launch, ports).await?),
        _ => None,
    };
    // Without the usd feature the launch is never Some: parse_hardware refuses it.
    #[cfg(not(feature = "usd"))]
    if let Some(never) = hardware {
        match never {}
    }

    module.setup().await;

    // record whatever resolves first, then teardown unconditionally
    let failure = tokio::select! {
        _ = module.handle() => None,
        _ = shutdown.changed() => None,
        Some(res) = pub_tasks.join_next() => Some(("publish", res)),
    };

    module.teardown().await;
    #[cfg(feature = "usd")]
    drop(hardware_running);

    // if the result was an error, handle it here
    if let Some((name, res)) = failure {
        propagate_task_failure(name, res);
    }

    Ok(())
}

/// Log the resolved wiring of a module, tagged with the executable name.
fn log_wiring<C: Debug>(exe: &str, topics: &HashMap<String, String>, config: &C) {
    for (port, topic) in topics {
        info!(exe = %exe, port = %port, topic = %topic, "topic mapping");
    }
    info!(exe = %exe, config = ?config, "config loaded");
}

fn exe_name() -> String {
    std::env::current_exe()
        .ok()
        .and_then(|p| p.file_name().map(|n| n.to_string_lossy().into_owned()))
        .unwrap_or_else(|| "unknown".to_string())
}

async fn run_fallible<M, T>(transport: T, json: serde_json::Value) -> io::Result<()>
where
    M: Module,
    T: Transport,
{
    let (topics, config) = parse_config_value::<M::Config>(&json)?;
    validate_config(&config)?;
    let tf_decl = parse_kind::<M>(&json)?;
    let hardware = parse_hardware::<M>(&json)?;
    transport.set_publisher_qos(json.get("qos").unwrap_or(&serde_json::Value::Null));

    log_wiring(&exe_name(), &topics, &config);

    let (tx, rx) = watch::channel(false);
    tokio::spawn(async move {
        if shutdown_signal().await.is_ok() {
            let _ = tx.send(true);
        }
    });

    run_module_core::<M, T>(Arc::new(transport), topics, config, tf_decl, hardware, rx).await
}

#[cfg(unix)]
async fn shutdown_signal() -> io::Result<()> {
    use tokio::signal::unix::{signal, SignalKind};

    let mut terminate = signal(SignalKind::terminate())?;
    tokio::select! {
        result = tokio::signal::ctrl_c() => result,
        _ = terminate.recv() => Ok(()),
    }
}

#[cfg(not(unix))]
async fn shutdown_signal() -> io::Result<()> {
    tokio::signal::ctrl_c().await
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde::Deserialize;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
    use std::sync::mpsc::{Receiver, Sender};
    use std::sync::{Arc, Mutex};
    use std::time::{Duration, Instant};
    use tokio::sync::Notify;

    /// Parse a raw config line the way `run` does, for exercising
    /// `parse_config_value` from the string form the coordinator sends.
    fn parse_config_json<C: DeserializeOwned + Serialize>(
        line: &str,
    ) -> io::Result<(HashMap<String, String>, C)> {
        parse_config_value(&parse_launch_config(line)?)
    }

    #[test]
    fn an_empty_launch_line_is_an_error_not_a_hang() {
        // The module is spawned with a pipe, so EOF arrives as an empty line.
        for line in ["", "\n", "not json"] {
            let err = parse_launch_config(line).expect_err("empty line rejected");
            assert_eq!(err.kind(), io::ErrorKind::InvalidData);
        }
    }

    type Inbound = (String, Vec<u8>);

    /// Mock push transport for testing receive/publish concurrency.
    ///
    /// `subscribe` registers callbacks. One delivery thread drains an inbound
    /// queue into them, independent of the publish path, like the real
    /// transports do.
    struct ControllableMockTransport {
        inbound: Sender<Inbound>,
        inbound_rx: Mutex<Option<Receiver<Inbound>>>,
        subscriptions: Arc<Mutex<HashMap<String, Vec<Dispatch>>>>,
        listening: Arc<AtomicBool>,
        publish_delay_ms: Arc<AtomicU64>,
        publish_entered: Arc<Notify>,
        publish_log: Arc<Mutex<Vec<Instant>>>,
        dispatch_entered: Arc<Notify>,
        dispatch_log: Arc<Mutex<Vec<Instant>>>,
        deliveries_started: Arc<AtomicU64>,
    }

    impl ControllableMockTransport {
        fn new() -> Self {
            let (inbound, inbound_rx) = std::sync::mpsc::channel();
            Self {
                inbound,
                inbound_rx: Mutex::new(Some(inbound_rx)),
                subscriptions: Arc::new(Mutex::new(HashMap::new())),
                listening: Arc::new(AtomicBool::new(false)),
                publish_delay_ms: Arc::new(AtomicU64::new(0)),
                publish_entered: Arc::new(Notify::new()),
                publish_log: Arc::new(Mutex::new(Vec::new())),
                dispatch_entered: Arc::new(Notify::new()),
                dispatch_log: Arc::new(Mutex::new(Vec::new())),
                deliveries_started: Arc::new(AtomicU64::new(0)),
            }
        }

        fn spawn_delivery_loop(&self) {
            let inbound_rx = self.inbound_rx.lock().unwrap().take().unwrap();
            let subscriptions = Arc::clone(&self.subscriptions);
            let dispatch_entered = Arc::clone(&self.dispatch_entered);
            let dispatch_log = Arc::clone(&self.dispatch_log);
            let deliveries_started = Arc::clone(&self.deliveries_started);
            std::thread::spawn(move || {
                for (channel, data) in inbound_rx {
                    deliveries_started.fetch_add(1, Ordering::SeqCst);
                    dispatch_entered.notify_one();
                    let callbacks = subscriptions.lock().unwrap().get(&channel).cloned();
                    if let Some(callbacks) = callbacks {
                        for cb in &callbacks {
                            cb.deliver(&data);
                        }
                    }
                    dispatch_log.lock().unwrap().push(Instant::now());
                }
            });
        }
    }

    impl crate::transport::Transport for ControllableMockTransport {
        async fn publish(&self, _channel: &str, _data: Vec<u8>) -> io::Result<()> {
            self.publish_entered.notify_one();
            let delay = self.publish_delay_ms.load(Ordering::Relaxed);
            if delay > 0 {
                tokio::time::sleep(Duration::from_millis(delay)).await;
            }
            self.publish_log.lock().unwrap().push(Instant::now());
            Ok(())
        }

        async fn subscribe(&self, channel: &str, on_msg: Dispatch) -> io::Result<()> {
            self.subscriptions
                .lock()
                .unwrap()
                .entry(channel.to_string())
                .or_default()
                .push(on_msg);
            if !self.listening.swap(true, Ordering::SeqCst) {
                self.spawn_delivery_loop();
            }
            Ok(())
        }
    }

    fn inject_inbound(inbound: &Sender<Inbound>, channel: &str, data: Vec<u8>) {
        inbound.send((channel.to_string(), data)).unwrap();
    }

    async fn wait_for(what: &str, mut cond: impl FnMut() -> bool) {
        let deadline = Instant::now() + Duration::from_secs(5);
        while !cond() {
            assert!(Instant::now() < deadline, "timed out waiting for {what}");
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    }

    #[derive(Debug, Deserialize, Serialize, Default, PartialEq)]
    #[serde(deny_unknown_fields)]
    struct TestConfig {
        value: i64,
        name: String,
    }

    // parse_config_json
    #[test]
    fn parses_topics_and_config() {
        let json = r#"{"topics": {"data": "/foo/data", "confirm": "/foo/confirm"}, "config": {"value": 42, "name": "hello"}}"#;
        let (topics, config) = parse_config_json::<TestConfig>(json).unwrap();
        assert_eq!(topics["data"], "/foo/data");
        assert_eq!(topics["confirm"], "/foo/confirm");
        assert_eq!(
            config,
            TestConfig {
                value: 42,
                name: "hello".into()
            }
        );
    }

    /// A config dict whose keys mean something in order (a camera rig, a pipeline) is only
    /// possible while serde_json carries the order it read.
    #[test]
    fn a_config_object_keeps_the_key_order_it_was_written_in() {
        let json = r#"{"topics": {}, "config": {"zeta": 1, "alpha": 2}}"#;
        let value: serde_json::Value = serde_json::from_str(json).unwrap();
        let keys: Vec<&str> = value["config"]
            .as_object()
            .unwrap()
            .keys()
            .map(String::as_str)
            .collect();
        assert_eq!(keys, ["zeta", "alpha"]);
    }

    #[test]
    fn missing_config_field_returns_error() {
        let json = r#"{"topics": {"data": "/foo/data"}}"#;
        let result = parse_config_json::<TestConfig>(json);
        assert!(result.is_err());
        assert!(result
            .unwrap_err()
            .to_string()
            .contains("missing 'config' field"));
    }

    #[test]
    fn null_config_succeeds_for_unit_type() {
        let json = r#"{"topics": {}, "config": null}"#;
        let (_topics, _config) = parse_config_json::<()>(json).unwrap();
    }

    #[test]
    fn null_config_errors_when_struct_expects_fields() {
        let json = r#"{"topics": {}, "config": null}"#;
        let result = parse_config_json::<TestConfig>(json);
        assert!(result.is_err());
    }

    #[test]
    fn empty_config_object_errors_when_struct_expects_fields() {
        let json = r#"{"topics": {}, "config": {}}"#;
        let result = parse_config_json::<TestConfig>(json);
        assert!(result.is_err());
    }

    #[test]
    fn config_with_wrong_type_returns_error() {
        let json = r#"{"topics": {}, "config": {"value": "not_a_number", "name": "x"}}"#;
        let result = parse_config_json::<TestConfig>(json);
        assert!(result.is_err());
        assert!(result
            .unwrap_err()
            .to_string()
            .contains("failed to deserialize config"));
    }

    #[test]
    fn missing_topics_field_gives_empty_map() {
        let json = r#"{"config": {"value": 1, "name": "x"}}"#;
        let (topics, _config) = parse_config_json::<TestConfig>(json).unwrap();
        assert!(topics.is_empty());
    }

    #[test]
    fn malformed_json_returns_error() {
        let result = parse_config_json::<()>("not json at all");
        assert!(result.is_err());
    }

    #[test]
    fn unknown_config_field_returns_error() {
        let json = r#"{"topics": {}, "config": {"value": 1, "name": "x", "unexpected": true}}"#;
        let result = parse_config_json::<TestConfig>(json);
        assert!(result.is_err());
    }

    // one-to-one key check: serde alone would accept a missing Option field as None.

    #[derive(Debug, Deserialize, Serialize)]
    #[serde(deny_unknown_fields)]
    struct OptionalConfig {
        required: i64,
        maybe: Option<i64>,
    }

    type MaybeI = Option<i64>;

    #[derive(Debug, Deserialize, Serialize)]
    #[serde(deny_unknown_fields)]
    struct AliasedConfig {
        required: i64,
        maybe: MaybeI,
    }

    #[test]
    fn missing_optional_field_is_rejected() {
        let json = r#"{"config": {"required": 1}}"#;
        let err = parse_config_json::<OptionalConfig>(json)
            .expect_err("a missing Option field must be rejected, not defaulted to None");
        assert!(err.to_string().contains("maybe"), "{err}");
    }

    #[test]
    fn missing_aliased_option_field_is_rejected() {
        let json = r#"{"config": {"required": 1}}"#;
        assert!(parse_config_json::<AliasedConfig>(json).is_err());
    }

    #[test]
    fn optional_field_sent_explicitly_succeeds() {
        let json = r#"{"config": {"required": 1, "maybe": null}}"#;
        let (_topics, config) = parse_config_json::<OptionalConfig>(json).unwrap();
        assert_eq!(config.maybe, None);
    }

    // validate_config

    #[derive(Debug, Deserialize, Validate)]
    struct RangedConfig {
        #[validate(range(min = 1, max = 10))]
        value: i64,
    }

    #[test]
    fn validate_config_passes_when_in_range() {
        let cfg = RangedConfig { value: 5 };
        assert!(validate_config(&cfg).is_ok());
    }

    #[test]
    fn validate_config_returns_invalid_data_when_out_of_range() {
        let cfg = RangedConfig { value: 0 };
        let err = validate_config(&cfg).expect_err("expected validation failure");
        assert_eq!(err.kind(), io::ErrorKind::InvalidData);
        let msg = err.to_string();
        assert!(msg.contains("value"), "error should name the field: {msg}");
        assert!(
            msg.contains("config validation failed"),
            "error should be framed: {msg}",
        );
    }

    #[test]
    fn empty_config_validates() {
        assert!(validate_config(&crate::module::NoConfig).is_ok());
    }

    // topic_for fallback

    fn topics(pairs: &[(&str, &str)]) -> HashMap<String, String> {
        pairs
            .iter()
            .map(|(p, t)| (p.to_string(), t.to_string()))
            .collect()
    }

    fn builder_with_topics(pairs: &[(&str, &str)]) -> Builder {
        Builder::new(topics(pairs))
    }

    #[test]
    fn unmapped_port_falls_back_to_slash_port() {
        let mut builder = builder_with_topics(&[]);
        assert_eq!(builder.topic_for("cmd_vel"), "/cmd_vel");
    }

    #[test]
    fn mapped_port_uses_given_topic() {
        let mut builder = builder_with_topics(&[("cmd_vel", "/robot/cmd_vel")]);
        assert_eq!(builder.topic_for("cmd_vel"), "/robot/cmd_vel");
    }

    #[test]
    fn input_uses_mapped_topic() {
        let mut builder = builder_with_topics(&[("data", "/test/data")]);
        let input = builder.input("data", |b| Ok(b.to_vec()));
        assert_eq!(input.topic, "/test/data");
    }

    #[test]
    fn input_falls_back_to_slash_port_when_unmapped() {
        let mut builder = builder_with_topics(&[]);
        let input = builder.input("data", |b| Ok(b.to_vec()));
        assert_eq!(input.topic, "/data");
    }

    #[test]
    fn output_uses_mapped_topic() {
        let mut builder = builder_with_topics(&[("cmd_vel", "/robot/cmd_vel")]);
        let output = builder.output("cmd_vel", |b: &Vec<u8>| b.clone());
        assert_eq!(output.topic, "/robot/cmd_vel");
    }

    #[test]
    fn topics_matching_ports_exactly_pass() {
        let mut builder = builder_with_topics(&[("cmd", "/robot/cmd"), ("odom", "/robot/odom")]);
        builder.input("cmd", |b| Ok(b.to_vec()));
        builder.output("odom", |b: &Vec<u8>| b.clone());
        builder.enforce_topics_match_ports().expect("exact match");
    }

    #[test]
    fn a_port_the_coordinator_never_sent_is_rejected() {
        let mut builder = builder_with_topics(&[("cmd", "/robot/cmd")]);
        builder.input("cmd", |b| Ok(b.to_vec()));
        builder.output("odom", |b: &Vec<u8>| b.clone());
        let err = builder
            .enforce_topics_match_ports()
            .expect_err("odom has no topic");
        assert!(err.to_string().contains("missing [\"odom\"]"), "{err}");
    }

    #[test]
    fn a_topic_no_port_claimed_is_rejected() {
        let mut builder = builder_with_topics(&[("cmd", "/robot/cmd"), ("stale", "/robot/stale")]);
        builder.input("cmd", |b| Ok(b.to_vec()));
        let err = builder
            .enforce_topics_match_ports()
            .expect_err("stale is unclaimed");
        assert!(err.to_string().contains("unexpected [\"stale\"]"), "{err}");
    }

    #[test]
    fn a_tf_field_claims_the_tf_topic() {
        let mut builder = builder_with_topics(&[("tf", "/tf#tf2_msgs.TFMessage")]);
        builder.tf();
        builder.enforce_topics_match_ports().expect("tf claimed");
    }

    #[test]
    fn a_module_with_no_ports_and_no_topics_passes() {
        let builder = builder_with_topics(&[]);
        builder
            .enforce_topics_match_ports()
            .expect("nothing to match");
    }

    #[test]
    fn io_uses_mapped_topic() {
        let mut builder = builder_with_topics(&[("cmd", "/robot/cmd")]);
        let io = builder.io("cmd", |b| Ok(b.to_vec()), |b: &Vec<u8>| b.clone());
        assert_eq!(io.topic, "/robot/cmd");
    }

    #[test]
    fn io_registers_one_route_and_one_publisher_on_the_same_topic() {
        let mut builder = builder_with_topics(&[("cmd", "/robot/cmd")]);
        let _io = builder.io("cmd", |b| Ok(b.to_vec()), |b: &Vec<u8>| b.clone());
        assert_eq!(builder.routes.get("/robot/cmd").map(Vec::len), Some(1));
        assert_eq!(builder.outputs.len(), 1);
        assert_eq!(builder.outputs[0].0, "/robot/cmd");
    }

    #[tokio::test]
    async fn io_receives_on_its_route_and_publishes_to_its_queue() {
        let mut builder = builder_with_topics(&[("cmd", "/robot/cmd")]);
        let mut io = builder.io("cmd", |b| Ok(b.to_vec()), |b: &Vec<u8>| b.clone());

        builder.routes["/robot/cmd"][0].dispatch(b"inbound");
        assert_eq!(io.recv().await.expect("inbound message"), b"inbound");

        io.publish(&b"outbound".to_vec()).await.expect("publish");
        let (_, rx) = &mut builder.outputs[0];
        assert_eq!(rx.recv().await.expect("published bytes"), b"outbound");
    }

    #[tokio::test]
    async fn io_publish_errors_when_the_publish_worker_is_gone() {
        let mut builder = builder_with_topics(&[]);
        let io = builder.io("cmd", |b| Ok(b.to_vec()), |b: &Vec<u8>| b.clone());
        builder.outputs.clear();
        let err = io
            .publish(&b"x".to_vec())
            .await
            .expect_err("publish should fail with no worker");
        assert_eq!(err.kind(), io::ErrorKind::BrokenPipe);
    }

    #[test]
    fn tf_uses_mapped_topic() {
        let mut builder = builder_with_topics(&[("tf", "/robot/tf")]);
        builder.tf();
        assert!(builder.routes.contains_key("/robot/tf"));
        assert_eq!(builder.outputs[0].0, "/robot/tf");
    }

    #[test]
    fn repeated_tf_calls_share_one_graph() {
        let mut builder = builder_with_topics(&[("tf", "/tf")]);
        builder.tf();
        builder.tf();
        assert_eq!(builder.outputs.len(), 1);
        assert_eq!(builder.routes.get("/tf").map(Vec::len), Some(1));
    }

    // recv/publish concurrency

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn slow_publish_does_not_block_dispatch() {
        let transport = ControllableMockTransport::new();
        let dispatch_log = transport.dispatch_log.clone();
        let publish_log = transport.publish_log.clone();
        let inbound = transport.inbound.clone();
        let publish_delay_ms = transport.publish_delay_ms.clone();
        let publish_entered = transport.publish_entered.clone();

        // set publishing to take 200ms
        publish_delay_ms.store(200, Ordering::Relaxed);

        let mut builder = Builder::new(topics(&[("data", "/data"), ("out", "/out")]));
        let _input = builder.input("data", |b| Ok(b.to_vec()));
        let output = builder.output("out", |b: &Vec<u8>| b.clone());

        subscribe_routes(&transport, builder.routes).await.unwrap();
        let transport = Arc::new(transport);
        let _pub_tasks = spawn_publish_tasks(Arc::clone(&transport), builder.outputs);

        // start the 200ms publish
        output.publish(&vec![0u8]).await.ok();

        // ensure the publish starts getting handled before we deliver
        tokio::time::timeout(Duration::from_secs(1), publish_entered.notified())
            .await
            .expect("publish task should pick up publish_rx within 1s");

        inject_inbound(&inbound, "/data", vec![42u8]);

        wait_for("dispatch to fire and publish to complete", || {
            !dispatch_log.lock().unwrap().is_empty() && !publish_log.lock().unwrap().is_empty()
        })
        .await;

        let dispatch_time = dispatch_log.lock().unwrap()[0];
        let publish_time = publish_log.lock().unwrap()[0];
        assert!(
            dispatch_time < publish_time,
            "expected dispatch to fire during the slow publish, not after it. \
             The receive path should be independent of publish latency."
        );
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn slow_dispatch_does_not_block_publish() {
        let transport = ControllableMockTransport::new();
        let publish_log = transport.publish_log.clone();
        let inbound = transport.inbound.clone();
        let dispatch_entered = transport.dispatch_entered.clone();

        let mut builder = Builder::new(topics(&[("slow", "/slow"), ("out", "/out")]));

        // block the delivery loop in decode until the test releases it
        static RECV_RELEASE: AtomicBool = AtomicBool::new(false);
        RECV_RELEASE.store(false, Ordering::SeqCst);
        let _input = builder.input("slow", |b| {
            let deadline = Instant::now() + Duration::from_secs(5);
            while !RECV_RELEASE.load(Ordering::SeqCst) && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(1));
            }
            Ok(b.to_vec())
        });
        let output = builder.output("out", |b: &Vec<u8>| b.clone());

        subscribe_routes(&transport, builder.routes).await.unwrap();
        let transport = Arc::new(transport);
        let _pub_tasks = spawn_publish_tasks(Arc::clone(&transport), builder.outputs);

        // send a message to the receiver
        inject_inbound(&inbound, "/slow", vec![1u8]);

        // make sure dispatch begins and blocks in decode before we publish
        tokio::time::timeout(Duration::from_secs(1), dispatch_entered.notified())
            .await
            .expect("delivery loop should pick up inbound within 1s");

        output.publish(&vec![42u8]).await.ok();

        // publish must complete while the delivery loop stays blocked in decode
        wait_for("publish to complete while dispatch is blocked", || {
            !publish_log.lock().unwrap().is_empty()
        })
        .await;

        // release the blocked decode so the runtime can shut down
        RECV_RELEASE.store(true, Ordering::SeqCst);
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn blocked_channel_does_not_stall_other_channels() {
        // Publish never returns on the block channel, other channels complete instantly.
        struct HeadOfLineMock {
            delivered: Arc<Mutex<Vec<String>>>,
        }
        impl crate::transport::Transport for HeadOfLineMock {
            async fn publish(&self, channel: &str, _data: Vec<u8>) -> io::Result<()> {
                if channel == "/block" {
                    std::future::pending::<()>().await;
                }
                self.delivered.lock().unwrap().push(channel.to_string());
                Ok(())
            }
            async fn subscribe(&self, _channel: &str, _on_msg: Dispatch) -> io::Result<()> {
                Ok(())
            }
        }

        let delivered = Arc::new(Mutex::new(Vec::new()));
        let transport = Arc::new(HeadOfLineMock {
            delivered: Arc::clone(&delivered),
        });

        let mut builder = Builder::new(topics(&[("block_out", "/block"), ("fast_out", "/fast")]));
        let block_out = builder.output("block_out", |b: &Vec<u8>| b.clone());
        let fast_out = builder.output("fast_out", |b: &Vec<u8>| b.clone());
        let _pub_tasks = spawn_publish_tasks(Arc::clone(&transport), builder.outputs);

        // Wedge the block channel, then publish on the fast channel.
        block_out.publish(&vec![1u8]).await.unwrap();
        fast_out.publish(&vec![2u8]).await.unwrap();

        // The fast channel delivers even though its sibling is stuck in publish.
        wait_for("fast channel delivery despite a blocked sibling", || {
            delivered.lock().unwrap().iter().any(|c| c == "/fast")
        })
        .await;
        assert!(
            !delivered.lock().unwrap().iter().any(|c| c == "/block"),
            "blocked channel must not have delivered"
        );
    }

    // propagate_task_failure

    #[tokio::test]
    async fn propagates_task_panic_payload() {
        let handle = tokio::spawn(async { panic!("kaboom") });
        let res = handle.await;

        let caught = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            propagate_task_failure("recv", res);
        }));

        let payload = caught.expect_err("expected helper to re-panic");
        let msg = payload
            .downcast_ref::<&'static str>()
            .copied()
            .expect("panic payload should be a string literal");
        assert_eq!(msg, "kaboom");
    }

    #[test]
    fn ok_does_not_panic() {
        propagate_task_failure("recv", Ok(()));
    }

    // subscribe_routes panic isolation

    struct PanicRoute;
    impl Route for PanicRoute {
        fn dispatch(&self, _data: &[u8]) {
            panic!("handler blew up");
        }
    }

    struct CountingRoute(Arc<AtomicU64>);
    impl Route for CountingRoute {
        fn dispatch(&self, _data: &[u8]) {
            self.0.fetch_add(1, Ordering::SeqCst);
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn panicking_route_does_not_starve_siblings_on_same_channel() {
        let transport = ControllableMockTransport::new();
        let inbound = transport.inbound.clone();

        let delivered = Arc::new(AtomicU64::new(0));
        let mut routes: HashMap<String, Vec<Box<dyn Route>>> = HashMap::new();
        routes.insert(
            "/data".to_string(),
            vec![
                Box::new(PanicRoute),
                Box::new(CountingRoute(Arc::clone(&delivered))),
            ],
        );

        subscribe_routes(&transport, routes).await.unwrap();
        inject_inbound(&inbound, "/data", vec![7u8]);

        wait_for("sibling route to receive despite the panic", || {
            delivered.load(Ordering::SeqCst) == 1
        })
        .await;
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn full_input_blocks_dispatch_instead_of_dropping() {
        let transport = ControllableMockTransport::new();
        let inbound = transport.inbound.clone();
        let dispatch_log = transport.dispatch_log.clone();
        let deliveries_started = transport.deliveries_started.clone();

        let mut builder = Builder::new(topics(&[("data", "/data")]));
        let mut input = builder.input("data", |b| Ok(b.to_vec()));
        subscribe_routes(&transport, builder.routes).await.unwrap();

        // Nothing drains the input yet, as if the handler never returned.
        let total = INPUT_BUFFER_LEN + 4;
        for i in 0..total {
            inject_inbound(&inbound, "/data", vec![i as u8]);
        }

        wait_for(
            "delivery to enter the first message past the buffer",
            || deliveries_started.load(Ordering::SeqCst) == INPUT_BUFFER_LEN as u64 + 1,
        )
        .await;
        assert_eq!(
            dispatch_log.lock().unwrap().len(),
            INPUT_BUFFER_LEN,
            "delivery must block on a full input, not drop"
        );

        for i in 0..total {
            let msg = tokio::time::timeout(Duration::from_secs(1), input.recv())
                .await
                .expect("delivery resumes once the handler drains")
                .expect("input open");
            assert_eq!(msg, vec![i as u8]);
        }
        wait_for("delivery to finish", || {
            dispatch_log.lock().unwrap().len() == total
        })
        .await;
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn dropping_a_full_input_releases_blocked_delivery() {
        let transport = ControllableMockTransport::new();
        let inbound = transport.inbound.clone();
        let dispatch_log = transport.dispatch_log.clone();

        let mut builder = Builder::new(topics(&[("data", "/data")]));
        let input = builder.input("data", |b| Ok(b.to_vec()));
        subscribe_routes(&transport, builder.routes).await.unwrap();

        let total = INPUT_BUFFER_LEN + 4;
        for i in 0..total {
            inject_inbound(&inbound, "/data", vec![i as u8]);
        }
        wait_for("the input buffer to fill", || {
            dispatch_log.lock().unwrap().len() == INPUT_BUFFER_LEN
        })
        .await;

        drop(input);
        wait_for("the closed input to release the transport", || {
            dispatch_log.lock().unwrap().len() == total
        })
        .await;
    }

    #[tokio::test]
    async fn full_input_drops_on_try_deliver_instead_of_blocking() {
        let mut builder = Builder::new(topics(&[("data", "/data")]));
        let mut input = builder.input("data", |b| Ok(b.to_vec()));
        let routes = TopicRoutes(builder.routes.remove("/data").unwrap());

        for i in 0..INPUT_BUFFER_LEN {
            assert!(routes.try_deliver(&[i as u8]));
        }
        assert!(
            !routes.try_deliver(&[99u8]),
            "a full input must report the drop, not block"
        );

        assert_eq!(input.recv().await.unwrap(), vec![0u8]);
        assert!(routes.try_deliver(&[100u8]));
        for i in 1..INPUT_BUFFER_LEN {
            assert_eq!(input.recv().await.unwrap(), vec![i as u8]);
        }
        assert_eq!(input.recv().await.unwrap(), vec![100u8]);
    }

    // Exercises the code #[derive(Module)] generates for an #[io] field.
    mod derive_io {
        use super::*;
        use crate::Io;

        struct Msg(Vec<u8>);

        fn decode(bytes: &[u8]) -> io::Result<Msg> {
            Ok(Msg(bytes.to_vec()))
        }

        fn encode(msg: &Msg) -> Vec<u8> {
            msg.0.clone()
        }

        #[derive(crate::Module)]
        struct Echo {
            #[io(decode = decode, encode = encode)]
            cmd: Io<Msg>,
        }

        impl Echo {
            async fn handle_cmd(&mut self, msg: Msg) {
                if msg.0 == b"ping" {
                    self.cmd
                        .publish(&Msg(b"pong".to_vec()))
                        .await
                        .expect("publish");
                }
            }
        }

        #[tokio::test]
        async fn io_field_is_wired_to_its_handler_and_can_publish() {
            let mut builder = Builder::new(topics(&[("cmd", "/robot/cmd")]));
            let mut echo = Echo::build(&mut builder, NoConfig);

            builder.routes["/robot/cmd"][0].dispatch(b"ping");
            // Dropping the routes closes the sender, so handle() drains and returns.
            builder.routes.clear();
            echo.handle().await;

            let (topic, rx) = &mut builder.outputs[0];
            assert_eq!(topic, "/robot/cmd");
            assert_eq!(rx.recv().await.expect("handler reply"), b"pong");
        }
    }

    // Exercises a tf module: its kind, its frames field and its tf handler.
    mod derive_tf_kind {
        use super::*;
        use crate::tf::{Frames, Tf, Transform};

        #[derive(crate::Module)]
        #[module(kind = tf)]
        struct Odom {
            #[tf(handler = handle_tf)]
            tf: Tf,
            #[frames]
            frames: Frames,
            seen: Vec<String>,
        }

        impl Odom {
            async fn handle_tf(&mut self, transforms: Vec<Transform>) {
                self.seen.extend(transforms.into_iter().map(|t| t.child));
            }
        }

        fn launch(kind: Option<&str>) -> serde_json::Value {
            let mut json = serde_json::json!({
                "topics": {"tf": "/tf"},
                "config": null,
                "tf": {
                    "frames": {"world": "world", "body": "go2/base_link"},
                    "edges": [["world", "go2/base_link"]],
                    "skip_tf_checks": false,
                },
            });
            if let Some(kind) = kind {
                json["kind"] = kind.into();
            }
            json
        }

        #[test]
        fn launch_refuses_a_kind_the_module_is_not() {
            assert!(parse_kind::<Odom>(&launch(Some("tf"))).unwrap().is_some());
            for wrong in [Some("basic"), Some("hardware"), None] {
                let err = parse_kind::<Odom>(&launch(wrong)).unwrap_err();
                assert!(
                    err.to_string().contains("match #[module(kind = ...)]"),
                    "{err}"
                );
            }
        }

        #[tokio::test]
        async fn frames_come_from_the_launch_and_the_handler_gets_each_message() {
            let mut builder = Builder::new(topics(&[("tf", "/tf")]));
            builder.tf_decl = parse_kind::<Odom>(&launch(Some("tf"))).unwrap();
            let mut odom = Odom::build(&mut builder, NoConfig);
            assert_eq!(&odom.frames["body"], "go2/base_link");

            let body = Transform::new(
                "world",
                "go2/base_link",
                1.0,
                nalgebra::Isometry3::identity(),
            );
            builder.routes["/tf"][0].dispatch(
                &lcm_msgs::tf2_msgs::TFMessage {
                    transforms: vec![crate::tf::to_stamped(&body)],
                }
                .encode(),
            );
            builder.routes.clear();
            odom.handle().await;
            assert_eq!(odom.seen, ["go2/base_link"]);
            // Checked: the declared edge publishes, an undeclared one does not.
            odom.tf.publish(&[body]).await.expect("declared");
            let stray = Transform::new("world", "go2/lidar", 1.0, nalgebra::Isometry3::identity());
            assert!(odom.tf.publish(&[stray]).await.is_err());
        }
    }

    // Drives a kind = hardware module's library work end to end: tf_static, the republisher, and the files.
    #[cfg(feature = "usd")]
    mod hardware_kind {
        use super::*;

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

        #[derive(crate::Module)]
        #[module(kind = hardware)]
        struct Camera {}

        fn launch() -> serde_json::Value {
            serde_json::json!({
                "kind": "hardware",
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

        fn output<'a>(builder: &'a mut Builder, topic: &str) -> &'a mut mpsc::Receiver<Vec<u8>> {
            &mut builder
                .outputs
                .iter_mut()
                .find(|(t, _)| t == topic)
                .expect(topic)
                .1
        }

        #[tokio::test]
        async fn publishes_its_static_tf_and_serves_its_files_from_launch() {
            let json = launch();
            let mut builder = Builder::new(topics(&[
                ("tf", "/tf"),
                ("tf_static", "/tf_static"),
                ("hardware_file_request", "/req"),
                ("hardware_file_response", "/res"),
            ]));
            builder.tf_decl = parse_kind::<Camera>(&json).unwrap();
            let hardware = parse_hardware::<Camera>(&json)
                .unwrap()
                .expect("a hardware section");
            let _camera = Camera::build(&mut builder, NoConfig);
            let ports = crate::hardware::HardwarePorts::claim(&mut builder);
            builder
                .enforce_topics_match_ports()
                .expect("the library claims every hardware port");
            let _running = crate::hardware::start(hardware, ports)
                .await
                .expect("starts");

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
            assert_eq!(
                edges(output(&mut builder, "/tf_static").recv().await.unwrap()),
                expected
            );
            assert_eq!(
                edges(output(&mut builder, "/tf").recv().await.unwrap()),
                expected
            );

            let announced =
                crate::usd::wire::decode_file(&output(&mut builder, "/res").recv().await.unwrap())
                    .unwrap();
            assert_eq!(announced.uri, "root.usda");
            assert!(String::from_utf8(announced.data)
                .unwrap()
                .contains("dimos:namespace = \"wrist\""));

            builder.routes["/req"][0]
                .dispatch(&crate::usd::wire::encode_request("files/nothing.usda"));
            let reply =
                crate::usd::wire::decode_file(&output(&mut builder, "/res").recv().await.unwrap())
                    .unwrap();
            assert_eq!(
                (reply.uri.as_str(), reply.data.len()),
                ("files/nothing.usda", 0)
            );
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
            let json = launch();
            let transport = Arc::new(Recording::default());
            let (published, mut publishes) = mpsc::unbounded_channel();
            *transport.published.lock().unwrap() = Some(published);
            let (stop, shutdown) = watch::channel(false);
            let mut running = tokio::spawn(run_module_core::<Camera, Recording>(
                Arc::clone(&transport),
                topics(&[
                    ("tf", "/tf"),
                    ("tf_static", "/tf_static"),
                    ("hardware_file_request", "/req"),
                    ("hardware_file_response", "/res"),
                ]),
                NoConfig,
                parse_kind::<Camera>(&json).unwrap(),
                parse_hardware::<Camera>(&json).unwrap(),
                shutdown,
            ));
            next_on(&mut publishes, &mut running, "/tf_static").await;
            next_on(&mut publishes, &mut running, "/res").await;
            // A request answered after tf_static went out shows the module is still serving.
            let request = transport.subscribed.lock().unwrap()["/req"].clone();
            request.deliver(&crate::usd::wire::encode_request("files/nothing.usda"));
            let reply =
                crate::usd::wire::decode_file(&next_on(&mut publishes, &mut running, "/res").await)
                    .unwrap();
            assert_eq!(reply.uri, "files/nothing.usda");
            stop.send(true).unwrap();
            running.await.unwrap().expect("a clean stop");
        }

        /// The next message published on `channel`, failing as soon as the module stops instead.
        async fn next_on(
            publishes: &mut mpsc::UnboundedReceiver<(String, Vec<u8>)>,
            running: &mut tokio::task::JoinHandle<io::Result<()>>,
            channel: &str,
        ) -> Vec<u8> {
            loop {
                tokio::select! {
                    published = publishes.recv() => {
                        let (on, data) = published.expect("the transport outlives the test");
                        if on == channel {
                            return data;
                        }
                    }
                    stopped = &mut *running => panic!("the module stopped before publishing on {channel}: {stopped:?}"),
                }
            }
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
            usds: crate::usd::HardwareUsds<ModuleTransport>,
            composed: Output<String>,
        }

        impl Module for Watcher {
            type Config = NoConfig;

            fn build(builder: &mut Builder, _: NoConfig) -> Self {
                Watcher {
                    usds: builder
                        .hardware_usds(
                            crate::usd::HardwareFileChannels::lcm(),
                            "wrist",
                            crate::usd::Options::default(),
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
            let json = launch();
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
            let channels = crate::usd::HardwareFileChannels::lcm();
            let (stop, shutdown) = watch::channel(false);
            let camera = tokio::spawn(run_module_core::<Camera, Loopback>(
                Arc::clone(&transport),
                topics(&[
                    ("tf", "/tf"),
                    ("tf_static", "/tf_static"),
                    ("hardware_file_request", &channels.request_channel("wrist")),
                    (
                        "hardware_file_response",
                        &channels.response_channel("wrist"),
                    ),
                ]),
                NoConfig,
                parse_kind::<Camera>(&json).unwrap(),
                parse_hardware::<Camera>(&json).unwrap(),
                shutdown.clone(),
            ));
            let watcher = tokio::spawn(run_module_core::<Watcher, Loopback>(
                Arc::clone(&transport),
                topics(&[("composed", "/composed")]),
                NoConfig,
                None,
                None,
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

        #[test]
        fn a_hardware_launch_without_its_section_is_refused() {
            let mut json = launch();
            json.as_object_mut().unwrap().remove("hardware");
            assert!(parse_hardware::<Camera>(&json).is_err());
        }
    }
}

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

//! The live fetcher: one request/response pair per namespace over any [`Transport`], recomposed whenever a part's USD changes.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Mutex, MutexGuard, Weak};
use std::time::Duration;

use dimos_module::transport::{ModuleTransport, Transport};
use dimos_module::Builder;
use dimos_usd::compose::{compose_parsed, is_strictly_under, Mounted};
use dimos_usd::{layers, ComposeError};
use openusd::sdf::Data;
use tokio::sync::{mpsc, watch, Notify};
use tokio::task::JoinHandle;

use crate::wire::{self, HardwareFileChannels};

/// Why a namespace or the fetcher itself was refused.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FetchError {
    /// The namespace is not `/`-separated prim names (no leading or trailing `/`, no empty segment).
    InvalidNamespace {
        namespace: String,
        reason: &'static str,
    },
    /// The namespace is not at or below the base namespace, so nothing was subscribed for it.
    OutsideBase { namespace: String, base: String },
    /// The fetcher spawns tasks, so it must be built inside a tokio runtime.
    NoRuntime,
    /// The transport refused a subscription.
    Transport(String),
}

impl std::fmt::Display for FetchError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FetchError::InvalidNamespace { namespace, reason } => {
                write!(f, "namespace {namespace:?} is invalid: {reason}")
            }
            FetchError::OutsideBase { namespace, base } => {
                write!(
                    f,
                    "namespace {namespace:?} is not at or below the base namespace {base:?}"
                )
            }
            FetchError::NoRuntime => write!(f, "HardwareUsds must be built inside a tokio runtime"),
            FetchError::Transport(message) => write!(f, "transport: {message}"),
        }
    }
}

impl std::error::Error for FetchError {}

/// Refuse a namespace that is not `/`-separated non-empty segments (the empty namespace is the top level).
pub fn check_namespace(namespace: &str) -> Result<(), FetchError> {
    let invalid = |reason| {
        Err(FetchError::InvalidNamespace {
            namespace: namespace.to_string(),
            reason,
        })
    };
    if namespace.is_empty() {
        return Ok(());
    }
    if namespace.starts_with('/') || namespace.ends_with('/') {
        return invalid("it starts or ends with '/'");
    }
    for segment in namespace.split('/') {
        let mut chars = segment.chars();
        let Some(first) = chars.next() else {
            return invalid("it has an empty segment");
        };
        if !(first.is_ascii_alphabetic() || first == '_')
            || !chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
        {
            return invalid("each segment must be a prim name ([A-Za-z_][A-Za-z0-9_]*)");
        }
    }
    Ok(())
}

/// The namespaces a tf frame could be a module's frame in, innermost first: `a/b/link` is `a/b`, `a`, then "".
pub fn frame_namespaces(frame: &str) -> Vec<String> {
    let segments: Vec<&str> = frame
        .split('/')
        .filter(|segment| !segment.is_empty())
        .collect();
    let mut namespaces: Vec<String> = (1..segments.len())
        .rev()
        .map(|count| segments[..count].join("/"))
        .collect();
    namespaces.push(String::new());
    namespaces
}

/// How the fetcher asks.
#[derive(Debug, Clone)]
pub struct Options {
    /// Ask again for what a namespace still owes this often (a namespace owing nothing is not woken by it); None asks only when a namespace is added or its USD arrives.
    pub reask_interval: Option<Duration>,
    /// The uris a module's USD is asked under, all at once; the first non-empty answer is its USD.
    pub usd_uris: Vec<String>,
    /// Also fetch every file the USD references (meshes, nested layers); off, only the layer is fetched.
    pub fetch_referenced_files: bool,
    /// The unmounted part; None: the one answered namespace with no other answered namespace above it.
    pub root_namespace: Option<String>,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            // A request sent before the transport has a route to the module is dropped unseen, so it is asked again until answered.
            reask_interval: Some(Duration::from_secs(1)),
            usd_uris: vec![wire::HARDWARE_USD.to_string()],
            fetch_referenced_files: false,
            root_namespace: None,
        }
    }
}

/// What `add_namespace` did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Added {
    /// The namespace is new: its response channel is subscribed and it is being asked.
    New,
    /// The namespace was added before; nothing was done.
    Known,
}

/// A namespace that is not fully in the composition yet.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Waiting {
    /// Its module has not sent its USD.
    Usd { namespace: String },
    /// Its USD is here but no composed part offers its mount frame (its namespace) yet.
    Mount { namespace: String },
    /// Referenced files not received yet (only with `fetch_referenced_files`).
    Files {
        namespace: String,
        uris: Vec<String>,
    },
}

/// The current composed USD and the generation it is (bumped whenever the USDA changes).
#[derive(Debug, Clone)]
pub struct Composed {
    pub generation: u64,
    pub usda: Arc<str>,
    pub root: String,
    pub mounted: Vec<Mounted>,
}

#[derive(Debug, Clone)]
enum FileState {
    Asked,
    Received(Arc<[u8]>),
    /// The module answered with nothing: it does not provide this file.
    Missing,
}

#[derive(Default)]
struct Part {
    /// The USD as served, and the uri it came under.
    usd: Option<(String, Arc<[u8]>)>,
    parsed: Option<Data>,
    parse_error: Option<ComposeError>,
    files: BTreeMap<String, FileState>,
    /// Wakes this namespace's asker: its USD arrived (so its files are owed) or its module announced itself again.
    ask_now: Arc<Notify>,
}

#[derive(Default)]
struct State {
    parts: BTreeMap<String, Part>,
    composed: Option<Arc<Composed>>,
    compose_error: Option<ComposeError>,
    generation: u64,
}

struct Shared {
    options: Options,
    state: Mutex<State>,
    changes: watch::Sender<u64>,
    // How many replies were stored, so a waiter wakes on files as well as compositions.
    replies_taken: watch::Sender<u64>,
}

impl Shared {
    fn state(&self) -> MutexGuard<'_, State> {
        // A panic holding the lock leaves plain data behind, still usable.
        self.state
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// The uris `namespace` still has to be asked for.
    fn wanted(&self, namespace: &str) -> Vec<String> {
        let state = self.state();
        let Some(part) = state.parts.get(namespace) else {
            return Vec::new();
        };
        if part.usd.is_none() {
            return self.options.usd_uris.clone();
        }
        part.files
            .iter()
            .filter(|(_, file)| matches!(file, FileState::Asked))
            .map(|(uri, _)| uri.clone())
            .collect()
    }
}

/// Every HardwareModule USD at or below a base namespace, fetched over a [`Transport`] and composed into one.
pub struct HardwareUsds<T: Transport> {
    transport: Arc<T>,
    channels: HardwareFileChannels,
    base_namespace: String,
    shared: Arc<Shared>,
    askers: tokio::sync::Mutex<BTreeMap<String, JoinHandle<()>>>,
    replies: mpsc::UnboundedSender<(String, wire::File)>,
    worker: JoinHandle<()>,
}

impl<T: Transport> HardwareUsds<T> {
    /// A fetcher on `transport` (shared with the caller) over `channels`, limited to `base_namespace` and below ("" for the top level); call it inside a tokio runtime.
    pub fn new(
        transport: Arc<T>,
        channels: HardwareFileChannels,
        base_namespace: impl Into<String>,
        options: Options,
    ) -> Result<Self, FetchError> {
        let base_namespace = base_namespace.into();
        check_namespace(&base_namespace)?;
        let runtime = tokio::runtime::Handle::try_current().map_err(|_| FetchError::NoRuntime)?;
        let (changes, _) = watch::channel(0);
        let (replies_taken, _) = watch::channel(0);
        let shared = Arc::new(Shared {
            options,
            state: Mutex::new(State::default()),
            changes,
            replies_taken,
        });
        let (replies, received) = mpsc::unbounded_channel();
        let worker = runtime.spawn(take_replies(Arc::downgrade(&shared), received));
        Ok(HardwareUsds {
            transport,
            channels,
            base_namespace,
            shared,
            askers: tokio::sync::Mutex::new(BTreeMap::new()),
            replies,
            worker,
        })
    }

    /// Whether `namespace` is the base namespace or below it.
    pub fn covers(&self, namespace: &str) -> bool {
        namespace == self.base_namespace || is_strictly_under(namespace, &self.base_namespace)
    }

    /// Start asking the module in `namespace` for its USD; idempotent, and a namespace outside the base is refused before anything is subscribed.
    pub async fn add_namespace(&self, namespace: &str) -> Result<Added, FetchError> {
        check_namespace(namespace)?;
        if !self.covers(namespace) {
            return Err(FetchError::OutsideBase {
                namespace: namespace.to_string(),
                base: self.base_namespace.clone(),
            });
        }
        let mut askers = self.askers.lock().await;
        if askers.contains_key(namespace) {
            return Ok(Added::Known);
        }
        let replies = self.replies.clone();
        let owner = namespace.to_string();
        let on_reply = move |bytes: &[u8]| {
            if let Some(file) = wire::decode_file(bytes) {
                if replies.send((owner.clone(), file)).is_err() {
                    tracing::debug!(namespace = %owner, "a reply arrived after the fetcher was dropped");
                }
            }
        };
        self.transport
            .subscribe(
                &self.channels.response_channel(namespace),
                Arc::new(on_reply),
            )
            .await
            .map_err(|error| FetchError::Transport(error.to_string()))?;
        let ask_now = self
            .shared
            .state()
            .parts
            .entry(namespace.to_string())
            .or_default()
            .ask_now
            .clone();
        let asker = tokio::spawn(ask(
            Arc::downgrade(&self.shared),
            self.transport.clone(),
            namespace.to_string(),
            self.channels.request_channel(namespace),
            ask_now,
        ));
        askers.insert(namespace.to_string(), asker);
        Ok(Added::New)
    }

    /// Add every namespace a new tf frame `a/b/link` could belong to (`a/b`, `a`, ""), at or under the base; returns the ones that were new.
    pub async fn add_frame(&self, frame: &str) -> Result<Vec<String>, FetchError> {
        let mut added = Vec::new();
        for namespace in frame_namespaces(frame) {
            // A tf frame need not be a module's, so a namespace that cannot be one is skipped.
            if check_namespace(&namespace).is_err() || !self.covers(&namespace) {
                continue;
            }
            if self.add_namespace(&namespace).await? == Added::New {
                added.push(namespace);
            }
        }
        Ok(added)
    }

    /// Every namespace added, answered or not.
    pub fn namespaces(&self) -> Vec<String> {
        self.shared.state().parts.keys().cloned().collect()
    }

    /// The current composed USD, None until the root part has answered.
    pub fn composed(&self) -> Option<Arc<Composed>> {
        self.shared.state().composed.clone()
    }

    /// The generation of the composed USD: 0 before any, bumped whenever its USDA changes.
    pub fn generation(&self) -> u64 {
        self.shared.state().generation
    }

    /// A receiver of the generation, woken whenever the composed USD changes.
    pub fn changes(&self) -> watch::Receiver<u64> {
        self.shared.changes.subscribe()
    }

    /// A receiver of how many replies (USDs and files) were stored, woken on each.
    pub fn replies(&self) -> watch::Receiver<u64> {
        self.shared.replies_taken.subscribe()
    }

    /// The namespaces not fully in the composition yet, and what each waits for.
    pub fn waiting(&self) -> Vec<Waiting> {
        let state = self.shared.state();
        let placed: BTreeSet<&str> = state
            .composed
            .iter()
            .flat_map(|composed| {
                std::iter::once(composed.root.as_str()).chain(
                    composed
                        .mounted
                        .iter()
                        .map(|mounted| mounted.namespace.as_str()),
                )
            })
            .collect();
        let mut waiting = Vec::new();
        for (namespace, part) in &state.parts {
            if part.usd.is_none() {
                waiting.push(Waiting::Usd {
                    namespace: namespace.clone(),
                });
                continue;
            }
            if !placed.contains(namespace.as_str()) {
                waiting.push(Waiting::Mount {
                    namespace: namespace.clone(),
                });
            }
            let uris: Vec<String> = part
                .files
                .iter()
                .filter(|(_, file)| matches!(file, FileState::Asked))
                .map(|(uri, _)| uri.clone())
                .collect();
            if !uris.is_empty() {
                waiting.push(Waiting::Files {
                    namespace: namespace.clone(),
                    uris,
                });
            }
        }
        waiting
    }

    /// What keeps parts out of the composition: USDs that do not parse, and the last composition's failure.
    pub fn problems(&self) -> Vec<ComposeError> {
        let state = self.shared.state();
        state
            .parts
            .values()
            .filter_map(|part| part.parse_error.clone())
            .chain(state.compose_error.clone())
            .collect()
    }

    /// The referenced files received from `namespace`'s module (uri relative to its USD -> bytes); the composition names each at `<namespace>/<uri>`.
    pub fn files(&self, namespace: &str) -> BTreeMap<String, Arc<[u8]>> {
        let state = self.shared.state();
        let Some(part) = state.parts.get(namespace) else {
            return BTreeMap::new();
        };
        part.files
            .iter()
            .filter_map(|(uri, file)| match file {
                FileState::Received(data) => Some((uri.clone(), data.clone())),
                _ => None,
            })
            .collect()
    }
}

impl HardwareUsds<ModuleTransport> {
    /// A fetcher on the module's own transport (no second session), from `build`; add namespaces from `setup` on.
    pub fn for_module(
        builder: &Builder,
        channels: HardwareFileChannels,
        base_namespace: impl Into<String>,
        options: Options,
    ) -> Result<Self, FetchError> {
        Self::new(
            Arc::new(builder.transport()),
            channels,
            base_namespace,
            options,
        )
    }
}

impl<T: Transport> Drop for HardwareUsds<T> {
    fn drop(&mut self) {
        // The transport has no unsubscribe, so the response subscriptions stay, their replies dropped.
        self.worker.abort();
        for asker in self.askers.get_mut().values() {
            asker.abort();
        }
    }
}

/// Ask `namespace` for whatever it still owes each time `ask_now` wakes (and, while it owes something, every `reask_interval` if set), until the fetcher is gone.
async fn ask<T: Transport>(
    shared: Weak<Shared>,
    transport: Arc<T>,
    namespace: String,
    request_channel: String,
    ask_now: Arc<Notify>,
) {
    loop {
        let Some(live) = shared.upgrade() else {
            return;
        };
        let (wanted, reask_interval) = (live.wanted(&namespace), live.options.reask_interval);
        drop(live);
        let owes = !wanted.is_empty();
        for uri in wanted {
            if let Err(error) = transport
                .publish(&request_channel, wire::encode_request(&uri))
                .await
            {
                tracing::warn!(namespace, uri, %error, "Could not ask a HardwareModule for a file.");
            }
        }
        // A request sent before the module subscribes is lost, so only what is still owed is asked again after reask_interval; nothing owed sleeps until a USD arrives or is announced.
        match reask_interval.filter(|_| owes) {
            Some(interval) => {
                if tokio::time::timeout(interval, ask_now.notified())
                    .await
                    .is_err()
                {
                    tracing::trace!(namespace, "re-asking after reask_interval");
                }
            }
            None => ask_now.notified().await,
        }
    }
}

/// The uri `asset` names from the file at `from` (both relative to the module), or None for one outside it.
fn resolve_uri(from: &str, asset: &str) -> Option<String> {
    if asset.contains("://") || asset.starts_with('/') {
        return None;
    }
    let mut segments: Vec<&str> = from
        .rsplit_once('/')
        .map_or(Vec::new(), |(directory, _)| directory.split('/').collect());
    for segment in asset.split('/') {
        match segment {
            "" | "." => {}
            ".." => {
                segments.pop()?;
            }
            name => segments.push(name),
        }
    }
    (!segments.is_empty()).then(|| segments.join("/"))
}

fn is_layer(uri: &str) -> bool {
    [".usd", ".usda", ".usdc"]
        .iter()
        .any(|extension| uri.ends_with(extension))
}

/// Mark every file `layer` (at `from`) references as asked, unless known already.
fn want_files(part: &mut Part, from: &str, layer: &Data) -> Result<(), ComposeError> {
    for asset in layers::asset_paths(layer)? {
        if let Some(uri) = resolve_uri(from, &asset) {
            part.files.entry(uri).or_insert(FileState::Asked);
        }
    }
    Ok(())
}

/// Store each reply, recomposing whenever a part's USD changes.
async fn take_replies(
    shared: Weak<Shared>,
    mut received: mpsc::UnboundedReceiver<(String, wire::File)>,
) {
    while let Some((namespace, file)) = received.recv().await {
        let Some(shared) = shared.upgrade() else {
            return;
        };
        if take_reply(&shared, &namespace, file) {
            recompose(&shared);
        }
        shared.replies_taken.send_modify(|taken| *taken += 1);
    }
}

/// Store one reply; true when the namespace's USD changed.
fn take_reply(shared: &Shared, namespace: &str, file: wire::File) -> bool {
    let fetch_files = shared.options.fetch_referenced_files;
    if shared.options.usd_uris.contains(&file.uri) {
        // Empty: the module does not provide its USD under this uri.
        if file.data.is_empty() {
            return false;
        }
        let parsed = layers::parse(&file.data, namespace);
        let mut state = shared.state();
        let Some(part) = state.parts.get_mut(namespace) else {
            return false;
        };
        // The USD again (an announcement from a restarted module): ask again for the files still owed.
        part.ask_now.notify_one();
        if part
            .usd
            .as_ref()
            .is_some_and(|(_, usd)| **usd == *file.data)
        {
            return false;
        }
        part.usd = Some((file.uri.clone(), Arc::from(file.data)));
        part.files.clear();
        let wanted = match &parsed {
            Ok(layer) if fetch_files => want_files(part, &file.uri, layer),
            _ => Ok(()),
        };
        match parsed.and_then(|layer| wanted.map(|()| layer)) {
            Ok(layer) => {
                part.parsed = Some(layer);
                part.parse_error = None;
            }
            Err(error) => {
                part.parsed = None;
                part.parse_error = Some(error);
            }
        }
        return true;
    }
    if !fetch_files {
        return false;
    }
    let nested = match (is_layer(&file.uri) && !file.data.is_empty())
        .then(|| layers::parse(&file.data, namespace))
    {
        Some(Ok(layer)) => Some(layer),
        Some(Err(error)) => {
            tracing::warn!(namespace, uri = %file.uri, %error, "a layer it serves does not parse, so the files it names are not fetched");
            None
        }
        None => None,
    };
    let mut state = shared.state();
    let Some(part) = state.parts.get_mut(namespace) else {
        return false;
    };
    if !matches!(part.files.get(&file.uri), Some(FileState::Asked)) {
        return false;
    }
    let taken = if file.data.is_empty() {
        FileState::Missing
    } else {
        FileState::Received(Arc::from(file.data))
    };
    part.files.insert(file.uri.clone(), taken);
    if let Some(layer) = nested {
        let owed_before = part.files.len();
        if let Err(error) = want_files(part, &file.uri, &layer) {
            tracing::warn!(namespace, uri = %file.uri, %error, "the files a layer it serves names cannot be listed");
        }
        if part.files.len() > owed_before {
            part.ask_now.notify_one();
        }
    }
    false
}

/// Compose every parsed part again, bumping the generation when the USDA changed.
fn recompose(shared: &Shared) {
    let parts: BTreeMap<String, Data> = shared
        .state()
        .parts
        .iter()
        .filter_map(|(namespace, part)| Some((namespace.clone(), part.parsed.clone()?)))
        .collect();
    let result = compose_parsed(&parts, shared.options.root_namespace.as_deref());
    let mut state = shared.state();
    match result {
        Ok(None) => state.compose_error = None,
        Err(error) => state.compose_error = Some(error),
        Ok(Some(composition)) => {
            state.compose_error = None;
            let same = state
                .composed
                .as_ref()
                .is_some_and(|composed| *composed.usda == *composition.usda);
            if !same {
                state.generation += 1;
                state.composed = Some(Arc::new(Composed {
                    generation: state.generation,
                    usda: Arc::from(composition.usda),
                    root: composition.root,
                    mounted: composition.mounted,
                }));
                shared.changes.send_replace(state.generation);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uris_resolve_inside_the_module_only() {
        assert_eq!(
            resolve_uri("root.usda", "files/meshes/a.usdc").as_deref(),
            Some("files/meshes/a.usdc")
        );
        assert_eq!(
            resolve_uri("files/x/y.usda", "./../z.usdc").as_deref(),
            Some("files/z.usdc")
        );
        assert_eq!(resolve_uri("root.usda", "../up.usdc"), None);
        assert_eq!(resolve_uri("root.usda", "/abs.usdc"), None);
        assert_eq!(resolve_uri("root.usda", "omniverse://host/a.usd"), None);
    }

    #[test]
    fn a_frame_names_its_prefixes_innermost_first() {
        assert_eq!(
            frame_namespaces("go2/head/lidar/imu"),
            ["go2/head/lidar", "go2/head", "go2", ""]
        );
        assert_eq!(frame_namespaces("/g1/head"), ["g1", ""]);
        assert_eq!(frame_namespaces("odom"), [""]);
    }
}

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

//! Every HardwareModule's `hardware.usda` at or under a root namespace, fetched over its
//! hardware_file_request/response (dimos/core/hardware_file_client.py, and the Controller's
//! hardwareFiles.ts): a new tf frame `a/b/link` asks `hardware.usda` of a/b and a, one request at
//! a time per namespace, asked again when the module announces itself, and fetched again when it
//! announces a changed one. Files are kept as the Python client keeps them, at
//! `<cache>/<sha256 hex>/<name>`, with each module's tree laid out beside its `hardware.usda`.
//! Only the layers it reaches are fetched: meshes are layers, and nothing else holds geometry.

use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use dimos_module::{SharedTransport, Transport};
use sha2::{Digest, Sha256};
use tokio::sync::mpsc;

use crate::file_info::FileInfo;

pub const HARDWARE_USD: &str = "hardware.usda";
const LAYER_EXTENSIONS: [&str; 3] = ["usda", "usdc", "usd"];

/// Called with a namespace and its `hardware.usda`, ready to open, each time it is (re)fetched.
pub type OnUsd = Arc<dyn Fn(&str, &Path) + Send + Sync>;

pub struct Fetcher {
    transport: SharedTransport,
    /// Channels with `{namespace}` where "<namespace>/" goes (nothing at the top level).
    request_channel: String,
    response_channel: String,
    cache: PathBuf,
    root: String,
    asked: Mutex<HashSet<String>>,
    on_usd: OnUsd,
}

impl Fetcher {
    pub fn new(
        transport: SharedTransport,
        request_channel: String,
        response_channel: String,
        cache: PathBuf,
        root: String,
        on_usd: OnUsd,
    ) -> Arc<Self> {
        Arc::new(Self {
            transport,
            request_channel,
            response_channel,
            cache,
            root: root.trim_matches('/').to_string(),
            asked: Mutex::default(),
            on_usd,
        })
    }

    /// Ask each namespace a frame could belong to, at or under the root, that was not asked yet.
    pub fn on_frame(self: &Arc<Self>, frame: &str) {
        for namespace in frame_prefixes(frame) {
            if !under(&namespace, &self.root)
                || !self.asked.lock().unwrap().insert(namespace.clone())
            {
                continue;
            }
            let fetcher = self.clone();
            tokio::spawn(async move {
                if let Err(error) = fetcher.watch(&namespace).await {
                    tracing::warn!(namespace, %error, "Stopped fetching this namespace's hardware.usda.");
                }
            });
        }
    }

    fn channel(template: &str, namespace: &str) -> String {
        let prefix = if namespace.is_empty() {
            String::new()
        } else {
            format!("{namespace}/")
        };
        template.replace("{namespace}", &prefix)
    }

    /// Fetch the namespace's USD, then again whenever its module announces a different one.
    async fn watch(&self, namespace: &str) -> Result<(), String> {
        let (sender, replies) = mpsc::unbounded_channel();
        let on_reply = move |data: &[u8]| {
            if let Ok(reply) = FileInfo::decode(data) {
                let _ = sender.send(reply);
            }
        };
        self.transport
            .subscribe(
                &Self::channel(&self.response_channel, namespace),
                Arc::new(on_reply),
            )
            .await
            .map_err(|e| e.to_string())?;
        let mut asking = Asking {
            transport: self.transport.clone(),
            channel: Self::channel(&self.request_channel, namespace),
            replies,
        };
        let mut current: Option<String> = None;
        loop {
            let usd = asking.ask(HARDWARE_USD, current.as_deref()).await?;
            if usd.sha256.is_some() && usd.sha256 != current {
                let stored = match self.store(&usd) {
                    Ok(stored) => stored,
                    // A header for a file not kept here: ask for the whole of it.
                    Err(_) if usd.content.is_none() => {
                        self.store(&asking.ask(HARDWARE_USD, None).await?)?
                    }
                    Err(error) => return Err(error),
                };
                self.fetch_layers(&mut asking, &stored).await?;
                tracing::info!(namespace, usd = %stored.display(), "Fetched a HardwareModule's USD.");
                (self.on_usd)(namespace, &stored);
                current = usd.sha256;
            }
            // Until its module announces (or serves anyone) a different hardware.usda.
            loop {
                let reply = asking.next().await?;
                if reply.uri == HARDWARE_USD && reply.sha256.is_some() && reply.sha256 != current {
                    break;
                }
            }
        }
    }

    /// Fetch every layer the tree under `usd` reaches that it lacks, each named relative to the layer naming it.
    async fn fetch_layers(&self, asking: &mut Asking, usd: &Path) -> Result<(), String> {
        let tree = usd.parent().unwrap().to_path_buf();
        let mut visited = HashSet::from([HARDWARE_USD.to_string()]);
        let mut layers = vec![HARDWARE_USD.to_string()];
        while let Some(layer) = layers.pop() {
            for named in named_layers(&tree.join(&layer))? {
                let Some(uri) = resolve_uri(&layer, &named) else {
                    tracing::warn!(
                        layer,
                        named,
                        "A layer names one outside its module; left out."
                    );
                    continue;
                };
                if !visited.insert(uri.clone()) {
                    continue;
                }
                if !tree.join(&uri).is_file() {
                    let reply = asking.ask(&uri, None).await?;
                    if reply.sha256.is_none() {
                        tracing::warn!(
                            uri,
                            "The module names a layer it cannot provide; its geometry is left out."
                        );
                        continue;
                    }
                    link(&tree, &uri, &self.store(&reply)?)?;
                }
                layers.push(uri);
            }
        }
        Ok(())
    }

    /// Where the reply's file is kept, written there if it was not yet.
    fn store(&self, reply: &FileInfo) -> Result<PathBuf, String> {
        let hex = reply
            .sha256
            .as_deref()
            .and_then(|s| s.strip_prefix("sha256:"))
            .filter(|h| h.len() == 64 && h.bytes().all(|b| b.is_ascii_hexdigit()))
            .ok_or_else(|| format!("{:?} came with {:?}, not a sha256", reply.uri, reply.sha256))?;
        let name = Path::new(&reply.uri)
            .file_name()
            .ok_or("a file with no name")?;
        let stored = self.cache.join(hex).join(name);
        if stored.is_file() {
            return Ok(stored);
        }
        let content = reply
            .content
            .as_ref()
            .ok_or_else(|| format!("{:?} came as a header, and is not kept", reply.uri))?;
        let digest: String = Sha256::digest(content)
            .iter()
            .map(|b| format!("{b:02x}"))
            .collect();
        if digest != hex {
            return Err(format!(
                "{:?} does not hash to the sha256 it came with",
                reply.uri
            ));
        }
        std::fs::create_dir_all(stored.parent().unwrap()).map_err(|e| e.to_string())?;
        let partial = stored.with_file_name(format!(
            ".{}.{}",
            name.to_string_lossy(),
            std::process::id()
        ));
        std::fs::write(&partial, content).map_err(|e| e.to_string())?;
        std::fs::rename(&partial, &stored).map_err(|e| e.to_string())?;
        Ok(stored)
    }
}

/// One request at a time to one module, waiting for its own reply.
struct Asking {
    transport: SharedTransport,
    channel: String,
    replies: mpsc::UnboundedReceiver<FileInfo>,
}

impl Asking {
    async fn next(&mut self) -> Result<FileInfo, String> {
        self.replies
            .recv()
            .await
            .ok_or_else(|| "the response subscription closed".to_string())
    }

    async fn ask(&mut self, uri: &str, held: Option<&str>) -> Result<FileInfo, String> {
        let request = FileInfo::request(uri, held);
        self.transport
            .publish(&self.channel, request.encode())
            .await
            .map_err(|e| e.to_string())?;
        loop {
            let reply = self.next().await?;
            // A header answers only a request holding its sha256 (or names a file the module cannot provide).
            if reply.uri == uri
                && (reply.content.is_some()
                    || reply.sha256.is_none()
                    || reply.sha256.as_deref() == held)
            {
                return Ok(reply);
            }
            if reply.uri == HARDWARE_USD && reply.content.is_none() {
                // The module announces hardware.usda when it starts, so a request sent before then goes again.
                self.transport
                    .publish(&self.channel, request.encode())
                    .await
                    .map_err(|e| e.to_string())?;
            }
        }
    }
}

/// The layer files a layer names itself (sublayers, references, payloads), as it authors them.
fn named_layers(layer: &Path) -> Result<Vec<String>, String> {
    let path = layer.to_str().ok_or("a cache path that is not UTF-8")?;
    let handle = openusd::sdf::LayerRegistry::default()
        .find_or_open(path)
        .map_err(|e| format!("cannot open {path}: {e}"))?
        .ok_or_else(|| format!("{path} is not a layer"))?;
    let mut named = Vec::new();
    openusd::usd_utils::modify_asset_paths(
        &handle,
        |asset| {
            let extension = Path::new(asset)
                .extension()
                .map(|e| e.to_string_lossy().to_string());
            if extension.is_some_and(|e| LAYER_EXTENSIONS.contains(&e.as_str())) {
                named.push(asset.to_string());
            }
            asset.to_string()
        },
        false,
    )
    .map_err(|e| e.to_string())?;
    Ok(named)
}

/// `named`, authored in the layer at `layer` (a uri), as a uri; None when it leaves the module.
fn resolve_uri(layer: &str, named: &str) -> Option<String> {
    if named.starts_with('/') || named.contains("://") {
        return None;
    }
    let mut parts: Vec<&str> = layer.split('/').collect();
    parts.pop();
    for part in named.split('/') {
        match part {
            "" | "." => {}
            ".." => {
                parts.pop()?;
            }
            part => parts.push(part),
        }
    }
    (!parts.is_empty()).then(|| parts.join("/"))
}

/// `uri` under the tree, pointing at the kept file.
fn link(tree: &Path, uri: &str, stored: &Path) -> Result<(), String> {
    let linked = tree.join(uri);
    if std::fs::read_link(&linked).is_ok_and(|target| target == stored) {
        return Ok(());
    }
    std::fs::create_dir_all(linked.parent().unwrap()).map_err(|e| e.to_string())?;
    let partial = linked.with_file_name(format!(
        ".{}.{}",
        linked.file_name().unwrap().to_string_lossy(),
        std::process::id()
    ));
    let _ = std::fs::remove_file(&partial);
    std::os::unix::fs::symlink(stored, &partial).map_err(|e| e.to_string())?;
    std::fs::rename(&partial, &linked).map_err(|e| e.to_string())
}

/// The namespaces a frame could be a module's frame in, innermost first: `a/b/link` is a/b, a, "".
pub fn frame_prefixes(frame: &str) -> Vec<String> {
    let parts: Vec<&str> = frame.split('/').filter(|p| !p.is_empty()).collect();
    let mut prefixes: Vec<String> = (1..parts.len())
        .rev()
        .map(|n| parts[..n].join("/"))
        .collect();
    prefixes.push(String::new());
    prefixes
}

/// Whether `namespace` is `root` or under it ("" is the top level, which holds every namespace).
pub fn under(namespace: &str, root: &str) -> bool {
    root.is_empty() || namespace == root || namespace.starts_with(&format!("{root}/"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_frame_asks_its_prefixes_at_or_under_the_root() {
        assert_eq!(
            frame_prefixes("go2/head/lidar/imu"),
            ["go2/head/lidar", "go2/head", "go2", ""]
        );
        assert_eq!(frame_prefixes("odom"), [""]);
        let asked: Vec<String> = frame_prefixes("g1/head/lidar")
            .into_iter()
            .filter(|n| under(n, "g1"))
            .collect();
        assert_eq!(asked, ["g1/head", "g1"]);
        assert!(under("g1", "") && !under("g10", "g1"));
        assert_eq!(
            resolve_uri("meshes/a.usda", "../b/c.usdc").as_deref(),
            Some("b/c.usdc")
        );
        assert_eq!(resolve_uri(HARDWARE_USD, "../escape.usdc"), None);
        assert_eq!(
            Fetcher::channel(
                "/{namespace}hardware_file_request#files.FileInfo",
                "g1/head"
            ),
            "/g1/head/hardware_file_request#files.FileInfo"
        );
        assert_eq!(
            Fetcher::channel("dimos/{namespace}hardware_file_request/files.FileInfo", ""),
            "dimos/hardware_file_request/files.FileInfo"
        );
    }
}

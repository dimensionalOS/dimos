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

//! What a HardwareModule provides: its USD as `root.usda` and every file it reaches as `files/<path under the folder they share>` (hardware/hardware_files.py).

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::path::{Path, PathBuf};

use openusd::sdf::{self, AbstractData, Data};
use openusd::{tf, vt};

use super::assets::{is_url, named_assets, normpath, rename_assets, resolve_asset};
use super::model::{export, parse, HardwareUsd, FRAMES_API};
use super::{error, failed, Result};
use crate::usd::layers;

/// The uri of the hardware's USD, announced whole once it can answer requests.
pub const HARDWARE_USD: &str = "root.usda";
/// The folder every other provided file is named under, so none can be named root.usda.
pub const FILES: &str = "files";
const LAYER_EXTENSIONS: [&str; 4] = ["usd", "usda", "usdc", "usdz"];
const LFS_POINTER: &[u8] = b"version https://git-lfs.github.com/spec/v1";

/// root.usda, and the file on this machine each `files/...` uri is.
#[derive(Clone, Debug)]
pub struct HardwareFiles {
    root_usda: Vec<u8>,
    files: BTreeMap<String, PathBuf>,
}

impl HardwareFiles {
    /// What `usd` provides from a module in `namespace`: frames named by `renamed` (prim path -> tf frame id), its prims under `/<namespace>`.
    pub(crate) fn build(
        usd: &HardwareUsd,
        namespace: &str,
        renamed: &[(String, String)],
    ) -> Result<Self> {
        let mut layer = usd.layer().clone();
        // Files as paths on this machine first (resolve_usd_assets), which build makes relative to provide them; a URL is left as it is.
        if let Some(root) = usd.asset_root() {
            rename_assets(&mut layer, &mut |asset| {
                let anchored = !is_url(asset) && !Path::new(asset).is_absolute();
                anchored.then(|| root.join(asset).to_string_lossy().into_owned())
            });
        }
        add_frames_api(&mut layer);
        let named: Vec<(&str, &str)> = renamed
            .iter()
            .map(|(frame, id)| (frame.as_str(), id.as_str()))
            .collect();
        let layer = layers::with_frame_names(&layer, namespace, &named)
            .map_err(failed("naming its frames"))?;
        let layer = layers::under_namespace(&layer, namespace)
            .map_err(failed("moving it under its namespace"))?;
        Self::from_layer(layer)
    }

    /// What a USD layer naming its files by absolute path provides; the layers it reaches name theirs relative to themselves.
    pub fn from_usda(usda: &str) -> Result<Self> {
        Self::from_layer(parse(usda)?)
    }

    fn from_layer(mut root: Data) -> Result<Self> {
        let mut unresolved = BTreeSet::new();
        let mut paths = BTreeSet::new();
        let mut absolute_in_nested = None;
        let mut opened: BTreeSet<String> = BTreeSet::new();
        // Each layer reached, with where it is (None for root.usda, which names its files by absolute path).
        let mut queue: VecDeque<(Option<String>, Data)> = VecDeque::from([(None, root.clone())]);
        while let Some((location, layer)) = queue.pop_front() {
            let anchor = location
                .as_deref()
                .and_then(|path| Path::new(path).parent());
            for name in named_assets(&layer) {
                if location.is_some()
                    && Path::new(&name).is_absolute()
                    && absolute_in_nested.is_none()
                {
                    absolute_in_nested = location.clone();
                }
                let path = normpath(&resolve_asset(anchor, &name));
                if !Path::new(&path).is_file() {
                    unresolved.insert(path);
                    continue;
                }
                paths.insert(path.clone());
                let is_layer = Path::new(&path)
                    .extension()
                    .and_then(|suffix| suffix.to_str())
                    .is_some_and(|suffix| LAYER_EXTENSIONS.contains(&suffix));
                if is_layer && opened.insert(path.clone()) {
                    let nested = openusd::sdf::Layer::open(&path)
                        .map_err(failed("opening a layer it names"))?;
                    let data = Data::from_abstract(nested.data())
                        .map_err(failed("reading a layer it names"))?;
                    queue.push_back((Some(path), data));
                }
            }
        }
        if !unresolved.is_empty() {
            return Err(error(format!(
                "this hardware's USD names files that are not there: {}",
                listed(&unresolved)
            )));
        }
        if let Some(layer) = absolute_in_nested {
            return Err(error(format!(
                "{layer} names a file by absolute path, so it cannot be provided as is"
            )));
        }
        let mut empty = BTreeSet::new();
        let mut pointers = BTreeSet::new();
        for path in &paths {
            let bytes = std::fs::read(path)
                .map_err(|cause| error(format!("{path} cannot be read: {cause}")))?;
            if bytes.is_empty() {
                empty.insert(path.clone());
            } else if bytes.starts_with(LFS_POINTER) {
                pointers.insert(path.clone());
            }
        }
        // An empty reply means a file cannot be provided, so no provided file may be empty.
        if !empty.is_empty() {
            return Err(error(format!(
                "this hardware's USD names empty files, which cannot be provided: {}",
                listed(&empty)
            )));
        }
        // LFS pulls are not ported: Python pulls a pointer here, this asks for it to be pulled.
        if !pointers.is_empty() {
            return Err(error(format!(
                "this hardware's USD names Git LFS pointers, not their content (run git lfs pull): {}",
                listed(&pointers)
            )));
        }
        // Named by path under files/, kept as laid out in the folder they share, so the layers that name each other relatively need no rewriting.
        let folder = common_folder(&paths);
        let files = paths
            .iter()
            .map(|path| (served(path, &folder), PathBuf::from(path)))
            .collect();
        rename_assets(&mut root, &mut |name| {
            Path::new(name)
                .is_absolute()
                .then(|| served(&normpath(name), &folder))
        });
        Ok(Self {
            root_usda: export(&root)?.into_bytes(),
            files,
        })
    }

    /// `root.usda` whole, published once the module can answer requests.
    pub fn announcement(&self) -> (&'static str, &[u8]) {
        (HARDWARE_USD, &self.root_usda)
    }

    /// The whole file `uri` names, or empty for a uri this does not provide.
    pub fn reply(&self, uri: &str) -> Vec<u8> {
        if uri == HARDWARE_USD {
            return self.root_usda.clone();
        }
        let path = uri
            .strip_prefix(FILES)
            .filter(|rest| rest.starts_with('/'))
            .and_then(|_| self.files.get(uri));
        let Some(path) = path else {
            return Vec::new();
        };
        std::fs::read(path).unwrap_or_else(|cause| {
            tracing::warn!(
                "hardware_file_request for {uri:?}: {} cannot be read: {cause}",
                path.display()
            );
            Vec::new()
        })
    }

    /// Each provided `files/...` uri -> the file on this machine it is.
    pub fn files(&self) -> &BTreeMap<String, PathBuf> {
        &self.files
    }

    /// root.usda's text.
    pub fn root_usda(&self) -> &[u8] {
        &self.root_usda
    }
}

/// DimosFramesAPI applied to the default prim as pxr's AddAppliedSchema does: last of an explicit list, else last of the prepended ones.
fn add_frames_api(layer: &mut Data) {
    let top = match layer
        .try_field(&sdf::Path::abs_root(), "defaultPrim")
        .ok()
        .flatten()
        .map(|value| value.into_owned())
    {
        Some(vt::Value::Token(name)) if !name.as_str().is_empty() => {
            sdf::Path::new(&format!("/{}", name.as_str()))
        }
        _ => return,
    };
    let Ok(top) = top else {
        return;
    };
    if layer.spec_type(&top).is_none() || layers::applies_api(layer, &top, FRAMES_API) {
        return;
    }
    let mut schemas = match layer
        .try_field(&top, "apiSchemas")
        .ok()
        .flatten()
        .map(|value| value.into_owned())
    {
        Some(vt::Value::TokenListOp(op)) => op,
        _ => sdf::TokenListOp::default(),
    };
    let api = tf::Token::from(FRAMES_API);
    let kind = if schemas.is_explicit() {
        sdf::ListOpType::Explicit
    } else {
        sdf::ListOpType::Prepended
    };
    schemas.remove_item(sdf::ListOpType::Deleted, &api);
    schemas.append_to(kind, api);
    layer.set_field(&top, "apiSchemas", vt::Value::TokenListOp(schemas));
}

/// The uri the file at `path` is provided as.
fn served(path: &str, folder: &str) -> String {
    let relative = if folder.is_empty() {
        path
    } else {
        path.strip_prefix(folder)
            .map(|rest| rest.trim_start_matches('/'))
            .unwrap_or(path)
    };
    format!("{FILES}/{relative}")
}

/// The deepest folder holding every file (os.path.commonpath of their folders), "" for none.
fn common_folder(paths: &BTreeSet<String>) -> String {
    let mut folders = paths.iter().map(|path| {
        Path::new(path)
            .parent()
            .unwrap_or(Path::new(""))
            .to_path_buf()
    });
    let Some(first) = folders.next() else {
        return String::new();
    };
    let mut common: Vec<_> = first.components().collect();
    for folder in folders {
        let shared = common
            .iter()
            .zip(folder.components())
            .take_while(|(a, b)| **a == *b)
            .count();
        common.truncate(shared);
    }
    common
        .iter()
        .collect::<PathBuf>()
        .to_string_lossy()
        .into_owned()
}

/// Paths as Python lists them in a message: `['a', 'b']`.
fn listed(paths: &BTreeSet<String>) -> String {
    let quoted: Vec<String> = paths.iter().map(|path| format!("'{path}'")).collect();
    format!("[{}]", quoted.join(", "))
}

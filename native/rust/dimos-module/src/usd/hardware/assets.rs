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

//! The files a layer names, renaming them, and the sha256 a prim declares for them (usd_utils/assets.py).

use std::collections::BTreeMap;
use std::path::Path;

use openusd::sdf::{self, AbstractData, Data};
use openusd::vt;
use sha2::{Digest, Sha256};

use super::{error, failed, Result};
use crate::usd::layers;

const HASH_ALGORITHM: &str = "sha256";

/// Whether `asset` is a URL (`omniverse://...`), which is not a file here: `^[A-Za-z][A-Za-z0-9+.-]+:/`.
pub fn is_url(asset: &str) -> bool {
    let Some((scheme, rest)) = asset.split_once(':') else {
        return false;
    };
    let mut letters = scheme.chars();
    let starts_with_letter = letters
        .next()
        .is_some_and(|first| first.is_ascii_alphabetic());
    starts_with_letter
        && scheme.len() >= 2
        && letters.all(|c| c.is_ascii_alphanumeric() || matches!(c, '+' | '.' | '-'))
        && rest.starts_with('/')
}

/// `sha256:<hex>` of `data`, as a prim's assetInfo version names a file.
pub fn asset_hash(data: &[u8]) -> String {
    let digest = Sha256::digest(data);
    let hex: String = digest.iter().map(|byte| format!("{byte:02x}")).collect();
    format!("{HASH_ALGORITHM}:{hex}")
}

/// The assetInfo version of a prim naming these files (path -> `sha256:<hex>`): `sha256:` then each hex digest, ordered by path, joined by ':'.
pub fn files_version(file_hashes: &BTreeMap<String, String>) -> Result<String> {
    if file_hashes.is_empty() {
        return Err(error("a prim naming no files has no version to declare"));
    }
    let digests: Vec<&str> = file_hashes
        .values()
        .map(|hash| hash.split_once(':').map_or("", |(_, hex)| hex))
        .collect();
    Ok(format!("{HASH_ALGORITHM}:{}", digests.join(":")))
}

/// `path` with `.`, `..` and repeated separators folded away, as Python's `os.path.normpath` does.
pub(crate) fn normpath(path: &str) -> String {
    let absolute = path.starts_with('/');
    let mut parts: Vec<&str> = Vec::new();
    for part in path.split('/') {
        match part {
            "" | "." => {}
            ".." if parts.last().is_some_and(|last| *last != "..") => {
                parts.pop();
            }
            ".." if absolute => {}
            _ => parts.push(part),
        }
    }
    let joined = parts.join("/");
    match (absolute, joined.is_empty()) {
        (true, _) => format!("/{joined}"),
        (false, true) => ".".to_string(),
        (false, false) => joined,
    }
}

/// Where a layer in `anchor` finds `asset`, as USD's default resolver says: a search path (no `./` or `../`) only when the file is there, else as written.
pub(crate) fn resolve_asset(anchor: Option<&Path>, asset: &str) -> String {
    if asset.is_empty() || is_url(asset) || Path::new(asset).is_absolute() {
        return asset.to_string();
    }
    let Some(anchor) = anchor else {
        return asset.to_string();
    };
    let anchored = anchor.join(asset).to_string_lossy().into_owned();
    let search_path = !(asset.starts_with("./") || asset.starts_with("../"));
    if search_path && !Path::new(&anchored).exists() {
        return asset.to_string();
    }
    anchored
}

/// Offer every asset path `data` states (sublayers, references, payloads, asset values, dictionaries) to `rename`, writing back what it returns; true when any changed.
pub(crate) fn rename_assets(
    data: &mut Data,
    rename: &mut dyn FnMut(&str) -> Option<String>,
) -> std::result::Result<bool, String> {
    let mut changed = false;
    for path in data.spec_paths() {
        let fields = data
            .list_fields(&path)
            .ok_or_else(|| format!("{path} is listed but holds no spec"))?;
        for field in fields {
            // A field listed with no value states no asset.
            let Some(value) = layers::field(data, &path, &field)? else {
                continue;
            };
            let renamed = if field == "subLayers" {
                match &value {
                    vt::Value::StringVec(layers) => {
                        renamed_strings(layers, rename).map(vt::Value::StringVec)
                    }
                    _ => None,
                }
            } else {
                renamed_value(&value, rename)
            };
            if let Some(renamed) = renamed {
                data.set_field(&path, &field, renamed);
                changed = true;
            }
        }
    }
    Ok(changed)
}

/// Every asset path `data` states, as written, URLs and empty ones left out.
pub(crate) fn named_assets(data: &dyn AbstractData) -> std::result::Result<Vec<String>, String> {
    let mut named = Vec::new();
    let mut copy =
        Data::from_abstract(data).map_err(|cause| format!("copying the layer: {cause}"))?;
    rename_assets(&mut copy, &mut |asset| {
        named.push(asset.to_string());
        None
    })?;
    named.retain(|asset| !asset.is_empty() && !is_url(asset));
    Ok(named)
}

/// The files one prim spec needs, as it names them: its listed references and payloads, its assetInfo identifier and its asset-valued attributes.
pub(crate) fn spec_asset_paths(data: &dyn AbstractData, prim: &sdf::Path) -> Result<Vec<String>> {
    let mut named = Vec::new();
    if let Some(vt::Value::ReferenceListOp(op)) = layers::field(data, prim, "references")? {
        named.extend(listed(&op).map(|reference| reference.asset_path.clone()));
    }
    if let Some(vt::Value::PayloadListOp(op)) = layers::field(data, prim, "payload")? {
        named.extend(listed(&op).map(|payload| payload.asset_path.clone()));
    }
    if let Some(vt::Value::Dictionary(info)) = layers::field(data, prim, "assetInfo")? {
        if let Some(identifier) = info.get_at("identifier") {
            collect_assets(identifier, &mut named);
        }
    }
    let properties = match layers::field(data, prim, sdf::ChildrenKey::PropertyChildren.as_str())? {
        Some(vt::Value::TokenVec(names)) => names,
        _ => Vec::new(),
    };
    for name in properties {
        let attribute = prim
            .append_property(name.as_str())
            .map_err(failed("naming a prim's attribute"))?;
        let asset_typed = matches!(
            layers::field(data, &attribute, "typeName")?,
            Some(vt::Value::Token(type_name)) if matches!(type_name.as_str(), "asset" | "asset[]")
        );
        if !asset_typed {
            continue;
        }
        for name in ["default", "timeSamples"] {
            if let Some(value) = layers::field(data, &attribute, name)? {
                collect_assets(&value, &mut named);
            }
        }
    }
    named.retain(|asset| !asset.is_empty());
    Ok(named)
}

/// The items a list op adds (explicit, added, prepended, appended), not those it deletes or orders.
fn listed<T: Clone + PartialEq + std::hash::Hash>(op: &sdf::ListOp<T>) -> impl Iterator<Item = &T> {
    op.explicit_items()
        .iter()
        .chain(op.added_items())
        .chain(op.prepended_items())
        .chain(op.appended_items())
}

fn collect_assets(value: &vt::Value, named: &mut Vec<String>) {
    renamed_value(value, &mut |asset| {
        named.push(asset.to_string());
        None
    });
}

fn renamed_strings(
    items: &[String],
    rename: &mut dyn FnMut(&str) -> Option<String>,
) -> Option<Vec<String>> {
    let mut changed = false;
    let renamed = items
        .iter()
        .map(|item| {
            let mut item = item.clone();
            rename_one(&mut item, rename, &mut changed);
            item
        })
        .collect();
    changed.then_some(renamed)
}

fn rename_one(
    path: &mut String,
    rename: &mut dyn FnMut(&str) -> Option<String>,
    changed: &mut bool,
) {
    let renamed = if path.is_empty() { None } else { rename(path) };
    if let Some(new) = renamed {
        path.clone_from(&new);
        changed.clone_from(&true);
    }
}

/// `value` with each asset path in it renamed, or None when none changes.
fn renamed_value(
    value: &vt::Value,
    rename: &mut dyn FnMut(&str) -> Option<String>,
) -> Option<vt::Value> {
    let mut changed = false;
    let renamed = match value {
        vt::Value::AssetPath(path) => {
            let mut authored = path.authored_path.clone();
            rename_one(&mut authored, rename, &mut changed);
            vt::Value::AssetPath(sdf::AssetPath::new(authored))
        }
        vt::Value::AssetPathVec(paths) => vt::Value::AssetPathVec(
            paths
                .iter()
                .map(|path| {
                    let mut authored = path.authored_path.clone();
                    rename_one(&mut authored, rename, &mut changed);
                    sdf::AssetPath::new(authored)
                })
                .collect(),
        ),
        vt::Value::ReferenceListOp(op) => {
            let mut op = op.clone();
            op.update(|reference| rename_one(&mut reference.asset_path, rename, &mut changed));
            vt::Value::ReferenceListOp(op)
        }
        vt::Value::PayloadListOp(op) => {
            let mut op = op.clone();
            op.update(|payload| rename_one(&mut payload.asset_path, rename, &mut changed));
            vt::Value::PayloadListOp(op)
        }
        vt::Value::Dictionary(dictionary) => {
            let mut entries: Vec<(String, vt::Value)> = Vec::new();
            for (key, entry) in dictionary.clone() {
                match renamed_value(&entry, rename) {
                    Some(new) => {
                        changed = true;
                        entries.push((key, new));
                    }
                    None => entries.push((key, entry)),
                }
            }
            vt::Value::Dictionary(entries.into_iter().collect())
        }
        vt::Value::TimeSamples(samples) => {
            let mut renamed = Vec::with_capacity(samples.len());
            for (time, sample) in samples {
                match renamed_value(sample, rename) {
                    Some(new) => {
                        changed = true;
                        renamed.push((*time, new));
                    }
                    None => renamed.push((*time, sample.clone())),
                }
            }
            vt::Value::TimeSamples(renamed)
        }
        _ => return None,
    };
    changed.then_some(renamed)
}

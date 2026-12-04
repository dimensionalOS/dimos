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

//! Composing namespaced hardware USDs into one, as dimos sim2's compose_usds does.

use std::collections::BTreeMap;

use openusd::sdf::{Data, Path};

use crate::usd::layers;

/// A part mounted into the composition: its namespace (its mount's tf frame) and the prim it went under.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Mounted {
    pub namespace: String,
    pub prim: String,
}

/// One composed USD: the root part with every part whose mount was found under it.
#[derive(Debug, Clone)]
pub struct Composition {
    /// Each part's relative asset paths point at `<namespace>/<uri>`, `uri` as its module serves the file.
    pub usda: String,
    pub root: String,
    pub mounted: Vec<Mounted>,
    /// Parts whose mount frame is not in the composition yet (its parent has not answered, or offers no such frame).
    pub unplaced: Vec<String>,
}

/// Why parts could not be composed (the last good composition is kept).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ComposeError {
    /// A part's USD is not a layer openusd can read.
    Parse { namespace: String, message: String },
    /// Moving or flattening a part's specs failed.
    Edit { namespace: String, message: String },
    /// Writing the composition as USDA failed.
    Export(String),
    /// Reading a value or naming a path in a layer failed.
    Read(String),
    /// More than one part has no other part above it; pass `Options::root_namespace` to pick one.
    SeveralRoots(Vec<String>),
    /// Two prims claim one tf frame id.
    FrameConflict {
        frame: String,
        first: String,
        second: String,
    },
    /// A `dimos:frame:` relationship must target exactly one prim.
    FrameTargets { relationship: String, count: usize },
    /// A layer with sublayers cannot move under a namespace.
    Sublayers { namespace: String },
    /// Frame names go on the default prim, which this layer does not declare.
    NoDefaultPrim { namespace: String },
}

impl std::fmt::Display for ComposeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ComposeError::Parse { namespace, message } => {
                write!(f, "the USD of {namespace:?} does not parse: {message}")
            }
            ComposeError::Edit { namespace, message } => {
                write!(f, "editing the USD of {namespace:?} failed: {message}")
            }
            ComposeError::Read(message) => write!(f, "reading a USD failed: {message}"),
            ComposeError::Export(message) => {
                write!(f, "exporting the composed USD failed: {message}")
            }
            ComposeError::SeveralRoots(roots) => {
                write!(
                    f,
                    "exactly one unmounted part is needed, and {roots:?} have no part above them"
                )
            }
            ComposeError::FrameConflict {
                frame,
                first,
                second,
            } => {
                write!(f, "the tf frame {frame:?} is both {first} and {second}")
            }
            ComposeError::FrameTargets {
                relationship,
                count,
            } => {
                write!(
                    f,
                    "{relationship} names {count} prims; a tf frame is one prim"
                )
            }
            ComposeError::Sublayers { namespace } => {
                write!(f, "cannot move a layer with sublayers under /{namespace}")
            }
            ComposeError::NoDefaultPrim { namespace } => {
                write!(f, "the USD of {namespace:?} declares no defaultPrim")
            }
        }
    }
}

impl std::error::Error for ComposeError {}

/// Whether `ancestor` is a namespace strictly above `namespace`.
pub(crate) fn is_strictly_under(namespace: &str, ancestor: &str) -> bool {
    if ancestor.is_empty() {
        return !namespace.is_empty();
    }
    namespace.len() > ancestor.len()
        && namespace.starts_with(ancestor)
        && namespace[ancestor.len()..].starts_with('/')
}

/// The unmounted part: `root` when given, else the one namespace with no other part above it.
fn pick_root<'a>(
    namespaces: impl Iterator<Item = &'a String> + Clone,
    root: Option<&str>,
) -> Result<Option<String>, ComposeError> {
    if let Some(root) = root {
        return Ok(namespaces
            .clone()
            .any(|namespace| namespace == root)
            .then(|| root.to_string()));
    }
    let tops: Vec<String> = namespaces
        .clone()
        .filter(|namespace| {
            !namespaces
                .clone()
                .any(|other| is_strictly_under(namespace, other))
        })
        .cloned()
        .collect();
    match tops.len() {
        0 => Ok(None),
        1 => Ok(tops.into_iter().next()),
        _ => Err(ComposeError::SeveralRoots(tops)),
    }
}

/// Every part (namespace -> its parsed layer) composed over the one unmounted part; None until that part is here.
pub(crate) fn compose_parsed(
    parts: &BTreeMap<String, Data>,
    root: Option<&str>,
) -> Result<Option<Composition>, ComposeError> {
    let Some(root) = pick_root(parts.keys(), root)? else {
        return Ok(None);
    };
    let Some(root_layer) = parts.get(&root) else {
        return Ok(None);
    };
    // A part's namespace is its mount's tf frame, which some part already placed has, so parents go first.
    let mut prims: BTreeMap<String, Path> = layers::world_frame_prims(root_layer)?;
    let mut waiting: Vec<&String> = parts
        .keys()
        .filter(|namespace| **namespace != root)
        .collect();
    let mut mounted_layers = Vec::new();
    let mut mounted = Vec::new();
    loop {
        let (ready, rest): (Vec<&String>, Vec<&String>) = waiting
            .into_iter()
            .partition(|namespace| prims.contains_key(namespace.as_str()));
        waiting = rest;
        if ready.is_empty() {
            break;
        }
        for namespace in ready {
            let (Some(layer), Some(under)) =
                (parts.get(namespace), prims.get(namespace.as_str()).cloned())
            else {
                continue;
            };
            let mut moved = layers::moved_under(layer, namespace, &under)?;
            layers::assets_under_namespace(&mut moved, namespace)?;
            prims.extend(layers::world_frame_prims(&moved)?);
            mounted_layers.push(moved);
            mounted.push(Mounted {
                namespace: namespace.clone(),
                prim: under.as_str().to_string(),
            });
        }
    }
    let mut root_with_assets = root_layer.clone();
    layers::assets_under_namespace(&mut root_with_assets, &root)?;
    let usda = layers::export(&layers::overlay(&root_with_assets, &mounted_layers)?)?;
    Ok(Some(Composition {
        usda,
        root,
        mounted,
        unplaced: waiting.into_iter().cloned().collect(),
    }))
}

/// Compose served hardware USDs (`(namespace, usda or usdc bytes)`), as sim2 does: exactly one unmounted root (`root`, or the one part no other part's namespace is above), and each other part moved under the prim of its mount's tf frame (its namespace), parents first. A part whose mount is not found yet is left in `unplaced`.
pub fn compose(
    parts: &[(&str, &[u8])],
    root: Option<&str>,
) -> Result<Option<Composition>, ComposeError> {
    let mut parsed = BTreeMap::new();
    for (namespace, bytes) in parts {
        parsed.insert(namespace.to_string(), layers::parse(bytes, namespace)?);
    }
    compose_parsed(&parsed, root)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strictly_under_needs_a_whole_segment() {
        assert!(is_strictly_under("m20/arm", "m20"));
        assert!(is_strictly_under("m20", ""));
        assert!(!is_strictly_under("m200", "m20"));
        assert!(!is_strictly_under("m20", "m20"));
        assert!(!is_strictly_under("", ""));
    }

    #[test]
    fn two_unrelated_tops_are_several_roots() {
        let names = ["a".to_string(), "b".to_string(), "a/x".to_string()];
        assert!(
            matches!(pick_root(names.iter(), None), Err(ComposeError::SeveralRoots(tops)) if tops == ["a", "b"])
        );
        assert_eq!(
            pick_root(names.iter(), Some("a")).ok().flatten().as_deref(),
            Some("a")
        );
    }
}

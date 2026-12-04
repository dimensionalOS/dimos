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

//! Sdf layer surgery, ported from dimos's usd_utils (layers.py, frames.py) and sim2's overlay_usds.

use std::collections::BTreeMap;
use std::sync::Arc;

use openusd::sdf::{
    self, AbstractData, ChildrenKey, CopyChildren, CopyChildrenArgs, CopyValue, CopyValueArgs,
    Data, Path, SpecType, Specifier,
};
use openusd::{tf, vt};

use crate::usd::hardware::{is_url, normpath, rename_assets};
use crate::usd::ComposeError;

/// The applied schema a HardwareModule's top prim carries, naming its tf frames.
pub const FRAMES_API: &str = "DimosFramesAPI";
/// A frames-API relationship `dimos:frame:<tf id with ':' for '/'>` targets the prim of that tf frame.
pub const FRAME_REL: &str = "dimos:frame:";
/// The frames-API attribute holding the module's namespace.
pub const NAMESPACE_ATTR: &str = "dimos:namespace";

/// A layer's specs, read from `usda`/`usdc` bytes into plain in-memory data.
pub fn parse(bytes: &[u8], namespace: &str) -> Result<Data, ComposeError> {
    let parse_error = |message: String| ComposeError::Parse {
        namespace: namespace.to_string(),
        message,
    };
    let layer = sdf::Layer::from_bytes(format!("hardware:{namespace}"), bytes.to_vec())
        .map_err(|error| parse_error(error.to_string()))?;
    let mut data = Data::rooted();
    let root = Path::abs_root();
    sdf::copy_spec_with(
        layer.data(),
        &root,
        &mut data,
        &root,
        |_| CopyValue::Copy,
        sdf::should_copy_children,
    )
    .map_err(|error| parse_error(error.to_string()))?;
    Ok(data)
}

/// The layer as USDA text.
pub fn export(data: Data) -> Result<String, ComposeError> {
    sdf::Layer::from_shared("composed", Arc::new(data))
        .export_to_string()
        .map_err(|error| ComposeError::Export(error.to_string()))
}

fn edit_error(namespace: &str) -> impl Fn(sdf::AuthoringError) -> ComposeError + '_ {
    move |error| ComposeError::Edit {
        namespace: namespace.to_string(),
        message: error.to_string(),
    }
}

fn path(text: &str, namespace: &str) -> Result<Path, ComposeError> {
    Path::new(text).map_err(|error| ComposeError::Edit {
        namespace: namespace.to_string(),
        message: error.to_string(),
    })
}

/// The prim at `/<namespace>`, or the pseudo-root for the top level.
pub fn namespace_path(namespace: &str) -> Result<Path, ComposeError> {
    if namespace.is_empty() {
        return Ok(Path::abs_root());
    }
    path(&format!("/{namespace}"), namespace)
}

fn child_names(data: &dyn AbstractData, at: &Path, key: ChildrenKey) -> Vec<tf::Token> {
    match data.try_field(at, key.as_str()) {
        Ok(Some(value)) => match value.into_owned() {
            vt::Value::TokenVec(names) => names,
            _ => Vec::new(),
        },
        _ => Vec::new(),
    }
}

fn prim_children(data: &dyn AbstractData, at: &Path) -> Vec<Path> {
    child_names(data, at, ChildrenKey::PrimChildren)
        .iter()
        .filter_map(|name| at.append_child(name.as_str()).ok())
        .collect()
}

fn field(data: &dyn AbstractData, at: &Path, name: &str) -> Option<vt::Value> {
    data.try_field(at, name)
        .ok()
        .flatten()
        .map(|value| value.into_owned())
}

fn is_def(data: &dyn AbstractData, at: &Path) -> bool {
    matches!(
        field(data, at, "specifier"),
        Some(vt::Value::Specifier(Specifier::Def))
    )
}

fn type_name(data: &dyn AbstractData, at: &Path) -> Option<String> {
    match field(data, at, "typeName") {
        Some(vt::Value::Token(token)) => Some(token.as_str().to_string()),
        _ => None,
    }
}

/// Whether the prim at `at` applies `api` (read off its apiSchemas list op).
pub fn applies_api(data: &dyn AbstractData, at: &Path, api: &str) -> bool {
    match field(data, at, "apiSchemas") {
        Some(vt::Value::TokenListOp(op)) => op
            .compose_over(&[])
            .iter()
            .any(|token| token.as_str() == api),
        _ => false,
    }
}

/// Every prim a stage would traverse (each one and its ancestors `def`), parents before children.
fn defined_prims(data: &dyn AbstractData, under: &Path, out: &mut Vec<Path>) {
    for child in prim_children(data, under) {
        if is_def(data, &child) {
            out.push(child.clone());
            defined_prims(data, &child, out);
        }
    }
}

/// `path` without its leading '/', as tf names a prim path.
fn frame_text(at: &Path) -> String {
    at.as_str().trim_start_matches('/').to_string()
}

/// Every tf frame id of a layer -> its prim path (frames.py world_frame_prims): named by a part's `dimos:frame:` rel, else its part's namespace + its path under the part's parent, else its own path.
pub fn world_frame_prims(data: &dyn AbstractData) -> Result<BTreeMap<String, Path>, ComposeError> {
    let mut found: BTreeMap<String, Path> = BTreeMap::new();
    let mut add = |frame: String, at: &Path| -> Result<(), ComposeError> {
        match found.get(&frame) {
            Some(first) if first != at => Err(ComposeError::FrameConflict {
                frame,
                first: first.as_str().to_string(),
                second: at.as_str().to_string(),
            }),
            Some(_) => Ok(()),
            None => {
                found.insert(frame, at.clone());
                Ok(())
            }
        }
    };
    let mut prims = Vec::new();
    defined_prims(data, &Path::abs_root(), &mut prims);
    let tops: Vec<&Path> = prims
        .iter()
        .filter(|at| applies_api(data, at, FRAMES_API))
        .collect();
    let under_a_top = |at: &Path| tops.iter().any(|top| at.has_prefix(top));
    // What no part holds (a hand-written scene, a raw USD) is called by its prim path.
    for at in prims.iter().filter(|at| !under_a_top(at)) {
        add(frame_text(at), at)?;
    }
    for top in &tops {
        let namespace = match field(
            data,
            &top.append_property(NAMESPACE_ATTR).unwrap_or_default(),
            "default",
        ) {
            Some(vt::Value::String(text)) => text,
            Some(vt::Value::Token(token)) => token.as_str().to_string(),
            _ => String::new(),
        };
        let mut named = Vec::new();
        for name in child_names(data, top, ChildrenKey::PropertyChildren) {
            let Some(frame) = name.as_str().strip_prefix(FRAME_REL) else {
                continue;
            };
            let relationship = top.append_property(name.as_str()).unwrap_or_default();
            let targets = match field(data, &relationship, "targetPaths") {
                Some(vt::Value::PathListOp(op)) => op.compose_over(&[]),
                _ => Vec::new(),
            };
            let [target] = targets.as_slice() else {
                return Err(ComposeError::FrameTargets {
                    relationship: relationship.as_str().to_string(),
                    count: targets.len(),
                });
            };
            add(frame.replace(':', "/"), target)?;
            named.push(target.clone());
        }
        let placed = top.parent().unwrap_or_else(Path::abs_root);
        let nested: Vec<&&Path> = tops
            .iter()
            .filter(|other| *other != top && other.has_prefix(top))
            .collect();
        for at in prims.iter().filter(|at| at.has_prefix(top)) {
            if nested.iter().any(|other| at.has_prefix(other)) || named.contains(at) {
                continue;
            }
            let relative = at.make_relative(&placed);
            let relative = relative.as_str();
            add(
                if namespace.is_empty() {
                    relative.to_string()
                } else {
                    format!("{namespace}/{relative}")
                },
                at,
            )?;
        }
    }
    Ok(found)
}

/// `path` with the first of `moves` that holds it re-rooted to where it went.
fn moved(at: &Path, moves: &[(Path, Path)]) -> Path {
    moves
        .iter()
        .find_map(|(old, new)| at.replace_prefix(old, new))
        .unwrap_or_else(|| at.clone())
}

/// A copy policy re-pointing every path into a moved prim (layers.py `_repath`), optionally dropping layer metadata.
fn repath<'a>(
    moves: &'a [(Path, Path)],
    keep_layer_metadata: bool,
) -> impl FnMut(CopyValueArgs<'_>) -> CopyValue + 'a {
    move |args| {
        if !keep_layer_metadata && matches!(args.spec_type, SpecType::PseudoRoot) {
            return CopyValue::Skip;
        }
        if args.value.has_embedded_paths() {
            CopyValue::Replace(args.value.remap_paths(|at| moved(at, moves)))
        } else {
            CopyValue::Copy
        }
    }
}

/// A children policy dropping every PhysicsScene prim (a mounted part's scene would be the world's second).
fn without_physics_scenes(
    src: &dyn AbstractData,
) -> impl FnMut(CopyChildrenArgs<'_>) -> CopyChildren + '_ {
    move |args| {
        if !matches!(args.children_field, ChildrenKey::PrimChildren) {
            return CopyChildren::All;
        }
        let kept = args
            .children
            .iter()
            .filter(|name| {
                let child = args.src_path.append_child(name.as_str());
                child.map_or(true, |child| {
                    type_name(src, &child).as_deref() != Some("PhysicsScene")
                })
            })
            .map(|name| (name.clone(), name.clone()))
            .collect();
        CopyChildren::Map(kept)
    }
}

/// Ensure each prim from the root down to `at` is a typeless `def` where nothing else defines it.
fn define_chain(data: &mut Data, at: &Path, namespace: &str) -> Result<(), ComposeError> {
    let mut chain: Vec<Path> = at.ancestors_below_root().collect();
    chain.sort_by_key(|prefix| prefix.as_str().len());
    for prefix in chain {
        if data.spec_type(&prefix).is_none() {
            sdf::PrimSpec::new(data, prefix.clone(), Specifier::Def, "")
                .map_err(edit_error(namespace))?;
        } else {
            data.set_field(&prefix, "specifier", vt::Value::Specifier(Specifier::Def));
        }
    }
    Ok(())
}

/// A namespaced part with what it holds under `/<namespace>` moved under `under`, every path into it following (layers.py usd_moved_under). A part not namespaced (served raw, as the M20 does) has its root prims moved.
pub fn moved_under(part: &Data, namespace: &str, under: &Path) -> Result<Data, ComposeError> {
    let namespaced = namespace_path(namespace)?;
    let holder = if part.spec_type(&namespaced).is_some() {
        namespaced
    } else {
        Path::abs_root()
    };
    let moves: Vec<(Path, Path)> = prim_children(part, &holder)
        .into_iter()
        .filter_map(|old| {
            let new = under.append_child(old.name()?).ok()?;
            Some((old, new))
        })
        .collect();
    let mut out = Data::rooted();
    define_chain(&mut out, under, namespace)?;
    for (old, new) in &moves {
        if type_name(part, old).as_deref() == Some("PhysicsScene") {
            continue;
        }
        sdf::copy_spec_with(
            part,
            old,
            &mut out,
            new,
            repath(&moves, false),
            without_physics_scenes(part),
        )
        .map_err(edit_error(namespace))?;
    }
    Ok(out)
}

/// The raw layer with every root prim moved under `/<namespace>` (typeless defs), every path into them following, and the namespace's first segment as default prim (layers.py usd_under_namespace).
pub fn under_namespace(raw: &Data, namespace: &str) -> Result<Data, ComposeError> {
    if namespace.is_empty() {
        return Ok(raw.clone());
    }
    if let Some(vt::Value::StringVec(sublayers)) = field(raw, &Path::abs_root(), "subLayers") {
        if !sublayers.is_empty() {
            return Err(ComposeError::Sublayers {
                namespace: namespace.to_string(),
            });
        }
    }
    let parent = namespace_path(namespace)?;
    let root = Path::abs_root();
    let moves: Vec<(Path, Path)> = prim_children(raw, &root)
        .into_iter()
        .filter_map(|old| {
            let new = parent.append_child(old.name()?).ok()?;
            Some((old, new))
        })
        .collect();
    let mut out = Data::rooted();
    sdf::copy_spec_with(raw, &root, &mut out, &root, repath(&moves, true), |_| {
        CopyChildren::Skip
    })
    .map_err(edit_error(namespace))?;
    define_chain(&mut out, &parent, namespace)?;
    for (old, new) in &moves {
        sdf::copy_spec_with(
            raw,
            old,
            &mut out,
            new,
            repath(&moves, true),
            sdf::should_copy_children,
        )
        .map_err(edit_error(namespace))?;
    }
    let first = namespace.split('/').next().unwrap_or(namespace);
    out.set_field(&root, "defaultPrim", vt::Value::token(first));
    Ok(out)
}

/// The raw layer with DimosFramesAPI on its default prim: `dimos:namespace`, and a `dimos:frame:<tf id>` rel per `(prim path without '/', tf frame id)` in `named` (frames.py usd_with_frame_names).
pub fn with_frame_names(
    raw: &Data,
    namespace: &str,
    named: &[(&str, &str)],
) -> Result<Data, ComposeError> {
    let top = match field(raw, &Path::abs_root(), "defaultPrim") {
        Some(vt::Value::Token(token)) if !token.as_str().is_empty() => {
            path(&format!("/{}", token.as_str()), namespace)?
        }
        _ => {
            return Err(ComposeError::NoDefaultPrim {
                namespace: namespace.to_string(),
            })
        }
    };
    let mut out = raw.clone();
    if !applies_api(&out, &top, FRAMES_API) {
        let mut schemas = match field(&out, &top, "apiSchemas") {
            Some(vt::Value::TokenListOp(op)) => op,
            _ => sdf::TokenListOp::default(),
        };
        schemas.prepend(tf::Token::from(FRAMES_API));
        out.set_field(&top, "apiSchemas", vt::Value::TokenListOp(schemas));
    }
    let attribute = top
        .append_property(NAMESPACE_ATTR)
        .map_err(|error| edit_error(namespace)(error.into()))?;
    if out.spec_type(&attribute).is_none() {
        sdf::AttributeSpec::new(
            &mut out,
            attribute.clone(),
            "string",
            sdf::Variability::Varying,
            false,
        )
        .map_err(edit_error(namespace))?;
    }
    out.set_field(
        &attribute,
        "default",
        vt::Value::String(namespace.to_string()),
    );
    for (prim, frame) in named {
        let relationship = top
            .append_property(format!("{FRAME_REL}{}", frame.replace('/', ":")))
            .map_err(|error| edit_error(namespace)(error.into()))?;
        if out.spec_type(&relationship).is_none() {
            sdf::RelationshipSpec::new(
                &mut out,
                relationship.clone(),
                sdf::Variability::Uniform,
                false,
            )
            .map_err(edit_error(namespace))?;
        }
        let target = path(&format!("/{prim}"), namespace)?;
        out.set_field(
            &relationship,
            "targetPaths",
            vt::Value::PathListOp(sdf::PathListOp::explicit([target])),
        );
    }
    Ok(out)
}

/// The root layer with each mounted layer flattened in (scene.py overlay_usds): the root's opinions and metadata win, then earlier mounted layers over later ones; a mounted layer's PhysicsScenes are gone already.
pub fn overlay(root: &Data, mounted: &[Data]) -> Result<Data, ComposeError> {
    let at = Path::abs_root();
    let mut out = Data::rooted();
    sdf::copy_spec_with(
        root,
        &at,
        &mut out,
        &at,
        |_| CopyValue::Copy,
        sdf::should_copy_children,
    )
    .map_err(edit_error(""))?;
    // Strongest first, each weaker layer filling only the fields nothing stronger holds.
    for layer in mounted {
        let stronger = out.clone();
        let fill = |args: CopyValueArgs<'_>| {
            if matches!(args.spec_type, SpecType::PseudoRoot)
                || stronger.has_field(args.dst_path, args.field)
            {
                CopyValue::Skip
            } else {
                CopyValue::Copy
            }
        };
        sdf::copy_spec_with(layer, &at, &mut out, &at, fill, sdf::should_copy_children)
            .map_err(edit_error(""))?;
    }
    Ok(out)
}

/// Every external file a layer names (references, payloads, asset attributes, sublayers), as authored.
pub fn asset_paths(data: &dyn AbstractData) -> Vec<String> {
    let mut found = Vec::new();
    for at in data.spec_paths() {
        for name in data.list_fields(&at).unwrap_or_default() {
            match field(data, &at, &name) {
                Some(vt::Value::AssetPath(asset)) => found.push(asset.authored_path),
                Some(vt::Value::AssetPathVec(assets)) => {
                    found.extend(assets.into_iter().map(|a| a.authored_path))
                }
                Some(vt::Value::ReferenceListOp(op)) => found.extend(
                    op.compose_over(&[])
                        .into_iter()
                        .map(|reference| reference.asset_path),
                ),
                Some(vt::Value::PayloadListOp(op)) => found.extend(
                    op.compose_over(&[])
                        .into_iter()
                        .map(|payload| payload.asset_path),
                ),
                Some(vt::Value::StringVec(layers)) if name == "subLayers" => found.extend(layers),
                _ => {}
            }
        }
    }
    found.retain(|asset| !asset.is_empty());
    found.sort();
    found.dedup();
    found
}

/// Each relative asset path in `layer` moved under `<namespace>/`, where a composition finds that part's files (paths leaving the module, absolute ones and URLs stay).
pub fn assets_under_namespace(layer: &mut Data, namespace: &str) {
    if namespace.is_empty() {
        return;
    }
    rename_assets(layer, &mut |asset| {
        if is_url(asset) || asset.contains("://") || asset.starts_with('/') {
            return None;
        }
        let inside = normpath(asset);
        (inside != ".." && !inside.starts_with("../")).then(|| format!("{namespace}/{inside}"))
    });
}

/// A raw hardware USD as a HardwareModule serves it (hardware_module.py `_hardware_files`): frame names for its `mounts` (`(prim path without '/', mount name)`, the mount's tf frame being `<namespace>/<mount name>`) on its default prim, then every root prim under `/<namespace>`.
pub fn served_usd(
    raw: &[u8],
    namespace: &str,
    mounts: &[(&str, &str)],
) -> Result<String, ComposeError> {
    let frames: Vec<(String, String)> = mounts
        .iter()
        .map(|(prim, name)| {
            (
                prim.to_string(),
                if namespace.is_empty() {
                    name.to_string()
                } else {
                    format!("{namespace}/{name}")
                },
            )
        })
        .collect();
    let named: Vec<(&str, &str)> = frames
        .iter()
        .map(|(prim, frame)| (prim.as_str(), frame.as_str()))
        .collect();
    let layer = with_frame_names(&parse(raw, namespace)?, namespace, &named)?;
    export(under_namespace(&layer, namespace)?)
}

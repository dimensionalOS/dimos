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

//! Whether a USD is a skeleton: joints and bodies in light layers, everything heavy (an extra) in files whose prims declare their sha256 (usd_utils/skeleton.py).

use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};
use std::path::Path;

use openusd::sdf::{self, AbstractData, ChildrenKey, Data, SpecType};
use openusd::{tf, usd, vt};

use super::assets::{asset_hash, files_version, is_url, normpath, resolve_asset, spec_asset_paths};
use super::model::{HardwareUsd, RIGID_BODY_API};
use super::{failed, Result};

const ARTICULATION_ROOT_API: &str = "PhysicsArticulationRootAPI";
// Prim types besides the point-based ones whose array data a skeleton layer may not hold itself.
const HEAVY_TYPES: [&str; 3] = ["GeomSubset", "PointInstancer", "BlendShape"];
// Attributes a skeleton layer may not hold on any prim (skinning weights).
const HEAVY_ATTRIBUTES: [&str; 2] = ["primvars:skel:jointWeights", "primvars:skel:jointIndices"];
const LFS_POINTER: &[u8] = b"version https://git-lfs.github.com/spec/v1";

/// A composed USD sorted into skeleton layers and extras, with the files each prim names.
struct Walk {
    stage: usd::Stage,
    problems: Vec<String>,
    /// Composed prim path -> the files (absolute paths) its specs in skeleton layers name.
    prim_files: BTreeMap<String, BTreeSet<String>>,
}

/// One layer of the stage: its data, and the directory its relative files resolve from.
struct Layer {
    identifier: String,
    data: Data,
    anchor: Option<std::path::PathBuf>,
}

/// Every way `usd` is not a skeleton USD, each saying what to change; only what its stage composes is checked, and a URL is skipped.
pub(crate) fn problems(usd: &HardwareUsd) -> Result<Vec<String>> {
    let mut walk = walk(usd)?;
    let named: BTreeSet<String> = walk.prim_files.values().flatten().cloned().collect();
    let hashes = file_hashes(&named, &mut walk.problems);
    for (path, files) in &walk.prim_files {
        if !files.iter().all(|file| hashes.contains_key(file)) {
            continue;
        }
        let expected = files_version(
            &files
                .iter()
                .map(|file| (file.clone(), hashes[file].clone()))
                .collect(),
        )?;
        let prim = walk
            .stage
            .prim(path.as_str())
            .map_err(failed("reading a prim's assetInfo"))?;
        let info: Option<vt::Value> = prim
            .metadata("assetInfo")
            .map_err(failed("reading a prim's assetInfo"))?;
        let found = match info {
            Some(vt::Value::Dictionary(info)) => info.get_at("version").cloned(),
            _ => None,
        };
        let what = match &found {
            Some(vt::Value::String(version)) if *version == expected => continue,
            Some(vt::Value::String(version)) => format!("declares '{version}'"),
            Some(other) => format!("declares {other:?}"),
            None => "declares no assetInfo version".to_string(),
        };
        let listed: Vec<&str> = files.iter().map(String::as_str).collect();
        walk.problems.push(format!(
            "{path} names {} but {what}: set its assetInfo version to '{expected}' (UsdModel.with_hashes() writes it)",
            listed.join(", ")
        ));
    }
    Ok(walk.problems)
}

/// `usd` with each prim naming files declaring them (files_version): `hashes` (absolute path -> sha256) where given, else each file's own.
pub(crate) fn with_hashes(
    usd: &HardwareUsd,
    hashes: &BTreeMap<String, String>,
) -> Result<HardwareUsd> {
    let mut walk = walk(usd)?;
    let named: BTreeSet<String> = walk.prim_files.values().flatten().cloned().collect();
    let unknown: BTreeSet<String> = named
        .iter()
        .filter(|path| !hashes.contains_key(*path))
        .cloned()
        .collect();
    let mut known: BTreeMap<String, String> = named
        .iter()
        .filter_map(|path| Some((path.clone(), hashes.get(path)?.clone())))
        .collect();
    known.extend(file_hashes(&unknown, &mut walk.problems));
    let mut layer = usd.layer().clone();
    for (path, files) in &walk.prim_files {
        if !files.iter().all(|file| known.contains_key(file)) {
            continue;
        }
        let version = files_version(
            &files
                .iter()
                .map(|file| (file.clone(), known[file].clone()))
                .collect(),
        )?;
        let at = sdf::Path::new(path).map_err(failed("naming a prim"))?;
        if layer.spec_type(&at).is_none() {
            sdf::PrimSpec::new(&mut layer, at.clone(), sdf::Specifier::Over, "")
                .map_err(failed("adding a prim"))?;
        }
        let mut info = match layer
            .try_field(&at, "assetInfo")
            .ok()
            .flatten()
            .map(|value| value.into_owned())
        {
            Some(vt::Value::Dictionary(info)) => info,
            _ => vt::Dictionary::new(),
        };
        info.set_at("version", vt::Value::String(version));
        layer.set_field(&at, "assetInfo", vt::Value::Dictionary(info));
    }
    Ok(usd.with_layer(layer))
}

/// The report a failed check raises with, every problem listed.
pub(crate) fn report(usd: &HardwareUsd, problems: &[String]) -> String {
    let source = usd.source_path().map(|path| path.display().to_string());
    let header = format!(
        "{} is not a skeleton USD ({} problem(s)). A skeleton keeps joints and rigid bodies in light layers, and names every heavy file (mesh, image, ...) from a prim whose assetInfo[\"version\"] declares its sha256:",
        source.as_deref().unwrap_or("an inline layer"),
        problems.len()
    );
    std::iter::once(header)
        .chain(problems.iter().map(|problem| format!("  - {problem}")))
        .collect::<Vec<_>>()
        .join("\n")
}

fn walk(usd: &HardwareUsd) -> Result<Walk> {
    let stage = usd.stage()?;
    let root_identifier = stage.root_layer().identifier().to_string();
    // Each layer's specs that the stage composes (unselected variants left out), and the prims they make.
    let mut specs: HashMap<String, Vec<(String, sdf::Path)>> = HashMap::new();
    let mut layers: HashMap<String, sdf::LayerHandle> = HashMap::new();
    let mut paths = Vec::new();
    let predicate = usd::PrimPredicate::ALL.with_instance_proxies(true);
    stage
        .traverse(predicate, |path| paths.push(path.clone()))
        .map_err(failed("traversing the USD"))?;
    for path in paths {
        let prim = stage
            .prim(path.clone())
            .map_err(failed("traversing the USD"))?;
        for site in prim
            .prim_stack()
            .map_err(failed("reading a prim's specs"))?
        {
            let identifier = site.layer.identifier().to_string();
            specs
                .entry(identifier.clone())
                .or_default()
                .push((path.as_str().to_string(), site.path.clone()));
            layers
                .entry(identifier)
                .or_insert_with(|| site.layer.clone());
        }
    }
    let registry = stage.schema_registry().clone();
    let read = |handle: &sdf::LayerHandle, anchor: Option<std::path::PathBuf>| -> Result<Layer> {
        let guard = handle.try_borrow().map_err(failed("reading a layer"))?;
        let data = Data::from_abstract(guard.data()).map_err(failed("reading a layer"))?;
        Ok(Layer {
            identifier: handle.identifier().to_string(),
            data,
            anchor,
        })
    };
    // A layer the stage holds, as Sdf.Layer.Find finds it by path.
    let find = |path: &str| -> Result<Option<Layer>> {
        let handle = match layers.get(path) {
            Some(handle) => Some(handle.clone()),
            None => stage.layer(path).map_err(failed("finding a layer"))?,
        };
        let anchor = Path::new(path).parent().map(Path::to_path_buf);
        handle.map(|handle| read(&handle, anchor)).transpose()
    };
    let no_specs = Vec::new();
    let stated = |identifier: &str| specs.get(identifier).unwrap_or(&no_specs);
    let is_physics_layer = |identifier: &str, data: &Data| {
        !physics_prims(data, stated(identifier), &registry).is_empty()
    };

    let root = read(&stage.root_layer(), usd.asset_root().map(Path::to_path_buf))?;
    let mut walk = Walk {
        stage: stage.clone(),
        problems: Vec::new(),
        prim_files: BTreeMap::new(),
    };
    let mut seen: BTreeSet<String> = BTreeSet::from([root_identifier.clone()]);
    let mut skeleton: VecDeque<Layer> = VecDeque::from([root]);
    let mut extras: Vec<String> = Vec::new();
    // Whether `path` is a skeleton layer (its composed specs author a joint, rigid body or articulation root), queued once to be walked.
    let mut is_skeleton = |path: &str, skeleton: &mut VecDeque<Layer>| -> Result<bool> {
        let Some(reached) = find(path)? else {
            return Ok(false);
        };
        if !is_physics_layer(&reached.identifier, &reached.data) {
            return Ok(false);
        }
        if seen.insert(reached.identifier.clone()) {
            skeleton.push_back(reached);
        }
        Ok(true)
    };
    while let Some(layer) = skeleton.pop_front() {
        let stated_here = stated(&layer.identifier);
        // The USD itself is read from text, so its layer is named by where it came from.
        let shown = if layer.identifier == root_identifier {
            usd.source_path().map_or_else(
                || "the inline USD".to_string(),
                |path| path.display().to_string(),
            )
        } else {
            layer.identifier.clone()
        };
        walk.problems.extend(inlined(
            &layer.data,
            &shown,
            stated_here,
            &stage,
            &registry,
        )?);
        for (composed, spec) in stated_here {
            for path in resolved(layer.anchor.as_deref(), spec_asset_paths(&layer.data, spec)) {
                walk.prim_files
                    .entry(composed.clone())
                    .or_default()
                    .insert(path.clone());
                if !is_skeleton(&path, &mut skeleton)? {
                    extras.push(path);
                }
            }
        }
        for path in resolved(layer.anchor.as_deref(), sublayers(&layer.data)) {
            if !is_skeleton(&path, &mut skeleton)? {
                walk.problems.push(format!(
                    "{shown} sublayers {path}, which is an extra, but no prim can declare a sublayer's sha256: reference it from a prim instead"
                ));
            }
        }
    }
    // What authors joints or bodies inside an extra: everything an extra reaches is an extra.
    let mut reached_from: HashMap<String, String> = extras
        .iter()
        .map(|path| (path.clone(), path.clone()))
        .collect();
    let mut visited: BTreeSet<String> = BTreeSet::new();
    let mut queue: VecDeque<String> = VecDeque::new();
    for path in extras {
        if visited.insert(path.clone()) {
            queue.push_back(path);
        }
    }
    while let Some(path) = queue.pop_front() {
        let Some(layer) = find(&path)? else {
            continue;
        };
        let stated_here = stated(&layer.identifier);
        let physics = physics_prims(&layer.data, stated_here, &registry);
        if !physics.is_empty() {
            walk.problems.push(format!(
                "{path} is an extra (reached through {}) but authors joints or bodies at {}: an extra holds only heavy data, so move those into a skeleton layer",
                reached_from[&path],
                physics.join(", ")
            ));
        }
        let mut names: Vec<String> = stated_here
            .iter()
            .flat_map(|(_, spec)| spec_asset_paths(&layer.data, spec))
            .collect();
        names.extend(sublayers(&layer.data));
        for child in resolved(layer.anchor.as_deref(), names) {
            if visited.insert(child.clone()) {
                reached_from.insert(child.clone(), reached_from[&path].clone());
                queue.push_back(child);
            }
        }
    }
    Ok(walk)
}

fn sublayers(data: &Data) -> Vec<String> {
    match data
        .try_field(&sdf::Path::abs_root(), "subLayers")
        .ok()
        .flatten()
        .map(|value| value.into_owned())
    {
        Some(vt::Value::StringVec(layers)) => layers,
        _ => Vec::new(),
    }
}

/// The absolute paths of the files a layer in `anchor` names: a URL is skipped, neither hashed nor checked.
fn resolved(anchor: Option<&Path>, assets: Vec<String>) -> Vec<String> {
    let skipped: Vec<&String> = assets.iter().filter(|asset| is_url(asset)).collect();
    if let Some(first) = skipped.first() {
        tracing::debug!(
            "the skeleton check skips {} URL(s), such as {first}",
            skipped.len()
        );
    }
    assets
        .iter()
        .filter(|asset| !is_url(asset))
        .map(|asset| normpath(&resolve_asset(anchor, asset)))
        .collect()
}

fn field(data: &Data, at: &sdf::Path, name: &str) -> Option<vt::Value> {
    data.try_field(at, name)
        .ok()
        .flatten()
        .map(|value| value.into_owned())
}

fn type_name(data: &Data, at: &sdf::Path) -> Option<String> {
    match field(data, at, "typeName") {
        Some(vt::Value::Token(name)) if !name.as_str().is_empty() => {
            Some(name.as_str().to_string())
        }
        _ => None,
    }
}

/// The prims these specs make a joint, rigid body or articulation root, by their paths in the layer.
fn physics_prims(
    data: &Data,
    specs: &[(String, sdf::Path)],
    registry: &usd::SchemaRegistry,
) -> Vec<String> {
    let joint = tf::Token::from("PhysicsJoint");
    let mut found = BTreeSet::new();
    for (_, spec) in specs {
        let schemas = match field(data, spec, "apiSchemas") {
            Some(vt::Value::TokenListOp(op)) => op.compose_over(&[]),
            _ => Vec::new(),
        };
        let is_joint = type_name(data, spec)
            .is_some_and(|name| registry.is_a(&tf::Token::from(name.as_str()), &joint));
        let is_body = schemas
            .iter()
            .any(|api| matches!(api.as_str(), RIGID_BODY_API | ARTICULATION_ROOT_API));
        if is_joint || is_body {
            found.insert(spec.as_str().to_string());
        }
    }
    found.into_iter().collect()
}

/// The attributes every gprim has (Gprim's and its bases'), which are light: those every concrete gprim type shares.
fn gprim_attributes(registry: &usd::SchemaRegistry) -> BTreeSet<String> {
    let gprim = tf::Token::from("Gprim");
    let mut shared: Option<BTreeSet<String>> = None;
    for info in registry.schema_infos() {
        let identifier = info.identifier();
        let Some(definition) = registry.concrete_prim_definition(identifier) else {
            continue;
        };
        if !registry.is_a(identifier, &gprim) {
            continue;
        }
        let names: BTreeSet<String> = definition
            .property_names()
            .iter()
            .map(|name| name.as_str().to_string())
            .collect();
        shared = Some(match shared {
            Some(shared) => shared.intersection(&names).cloned().collect(),
            None => names,
        });
    }
    shared.unwrap_or_default()
}

/// The heavy data a skeleton layer holds itself (geometry arrays, uv and normal primvars, skinning weights), each as what to move out.
fn inlined(
    data: &Data,
    shown: &str,
    specs: &[(String, sdf::Path)],
    stage: &usd::Stage,
    registry: &usd::SchemaRegistry,
) -> Result<Vec<String>> {
    let light = gprim_attributes(registry);
    let point_based = tf::Token::from("PointBased");
    let mut problems = Vec::new();
    // A layer composed into several prims holds each spec once.
    let mut order: Vec<&sdf::Path> = Vec::new();
    let mut composed_of: HashMap<&sdf::Path, &str> = HashMap::new();
    for (composed, spec) in specs {
        if composed_of.insert(spec, composed.as_str()).is_none() {
            order.push(spec);
        }
    }
    for spec in order {
        // An untyped spec (an `over`) holds the arrays of the type its prim composes to.
        let type_name = match type_name(data, spec) {
            Some(name) => Some(name),
            None => {
                let prim = stage
                    .prim(composed_of[spec])
                    .map_err(failed("reading a prim's type"))?;
                prim.type_name()
                    .map_err(failed("reading a prim's type"))?
                    .map(|name| name.as_str().to_string())
            }
        }
        .filter(|name| !name.is_empty());
        let mut geometry = BTreeSet::new();
        if let Some(name) = &type_name {
            let token = tf::Token::from(name.as_str());
            if HEAVY_TYPES.contains(&name.as_str()) || registry.is_a(&token, &point_based) {
                if let Some(definition) = registry.concrete_prim_definition(&token) {
                    for property in definition.property_names() {
                        let is_array = definition
                            .property(property)
                            .and_then(|defined| defined.type_name())
                            .is_some_and(|value_type| value_type.is_array());
                        if is_array && !light.contains(property.as_str()) {
                            geometry.insert(property.as_str().to_string());
                        }
                    }
                }
            }
        }
        let mut heavy: Vec<String> = attribute_specs(data, spec)
            .into_iter()
            .filter(|(name, value_type)| {
                let role_is_heavy = value_type.as_ref().is_some_and(|value_type| {
                    value_type.is_array()
                        && matches!(
                            value_type.role(),
                            Some(sdf::Role::TextureCoordinate | sdf::Role::Normal)
                        )
                });
                geometry.contains(name)
                    || HEAVY_ATTRIBUTES.contains(&name.as_str())
                    || role_is_heavy
            })
            .map(|(name, _)| name)
            .collect();
        heavy.sort();
        if !heavy.is_empty() {
            problems.push(format!(
                "{shown} is a skeleton layer but holds {} on {spec} itself: move that data into its own file, referenced from {spec}",
                heavy.join(", ")
            ));
        }
    }
    Ok(problems)
}

/// The attributes a prim spec holds itself, by name, with their value types.
fn attribute_specs(data: &Data, prim: &sdf::Path) -> Vec<(String, Option<sdf::ValueTypeName>)> {
    let names = match field(data, prim, ChildrenKey::PropertyChildren.as_str()) {
        Some(vt::Value::TokenVec(names)) => names,
        _ => Vec::new(),
    };
    names
        .iter()
        .filter_map(|name| {
            let at = prim.append_property(name.as_str()).ok()?;
            if data.spec_type(&at) != Some(SpecType::Attribute) {
                return None;
            }
            let value_type = match field(data, &at, "typeName") {
                Some(vt::Value::Token(type_name)) => sdf::ValueTypeName::find(type_name.as_str()),
                _ => None,
            };
            Some((name.as_str().to_string(), value_type))
        })
        .collect()
}

/// Each file's sha256; one that is not there, or is still a Git LFS pointer, is a problem instead.
fn file_hashes(paths: &BTreeSet<String>, problems: &mut Vec<String>) -> BTreeMap<String, String> {
    let mut hashes = BTreeMap::new();
    for path in paths {
        if !Path::new(path).is_file() {
            problems.push(format!("names {path}, which is not there"));
            continue;
        }
        match std::fs::read(path) {
            // LFS pulls are not ported: Python pulls a pointer here, this asks for it to be pulled.
            Ok(bytes) if bytes.starts_with(LFS_POINTER) => problems.push(format!(
                "names {path}, which is a Git LFS pointer, not its content: run git lfs pull"
            )),
            Ok(bytes) => {
                hashes.insert(path.clone(), asset_hash(&bytes));
            }
            Err(cause) => problems.push(format!("names {path}, which cannot be read: {cause}")),
        }
    }
    hashes
}

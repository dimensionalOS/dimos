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

//! A hardware USD's tf (robot/assets/model.py UsdModel, usd_utils/frames.py) and a HardwareModule's frame ids and edges (hardware/hardware_module.py).

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use dimos_module::nalgebra::{Matrix4, Quaternion, Unit, UnitQuaternion, Vector3};
use dimos_usd::assets::{normpath, rename_assets, resolve_asset};
use dimos_usd::layers::{self, FRAMES_API, FRAME_REL};
use openusd::sdf::{self, Data};
use openusd::{gf, usd};
use openusd_schemas::geom::{XformCache, Xformable, XformableExt};

use super::files::HardwareFiles;
use super::joints::{default_prim, usd_joints, Motion};
use super::{error, failed, skeleton, Result};

pub(crate) const RIGID_BODY_API: &str = "PhysicsRigidBodyAPI";
const SPAWN_API: &str = "DimosSpawnAPI";

/// One parent -> child edge of tf: frame ids (or frame paths), translation, and x, y, z, w rotation (w >= 0).
#[derive(Clone, Debug, PartialEq)]
pub struct TfEdge {
    pub parent: String,
    pub child: String,
    pub translation: [f64; 3],
    pub rotation: [f64; 4],
}

/// A hardware's USD layer, where its relative files resolve from, and the prims it names as tf frames besides the ones its physics makes.
#[derive(Clone, Debug)]
pub struct HardwareUsd {
    layer: Arc<Data>,
    source_path: Option<PathBuf>,
    asset_root: Option<PathBuf>,
    named_frames: BTreeSet<String>,
}

impl HardwareUsd {
    /// The USD at `path`, a `.usd` or `.usda` text layer (UsdModel.from_file).
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        if !matches!(
            path.extension().and_then(|suffix| suffix.to_str()),
            Some("usd" | "usda")
        ) {
            return Err(error(format!(
                "a hardware USD is a USD file, got {}; a URDF or Xacro source is RobotModel.from_file",
                path.display()
            )));
        }
        let bytes = std::fs::read(path)
            .map_err(|cause| error(format!("no USD file at {}: {cause}", path.display())))?;
        let text = String::from_utf8(bytes).map_err(|_| {
            error(format!(
                "{} is a binary (crate) USD layer; a scene travels as text, so export it as .usda",
                path.display()
            ))
        })?;
        Self::from_layer(&text, Some(path))
    }

    /// A USD layer's text; its relative files resolve beside `source_path` (UsdModel.from_layer).
    pub fn from_layer(text: &str, source_path: Option<&Path>) -> Result<Self> {
        let source_path = source_path.map(absolute);
        let asset_root = source_path
            .as_deref()
            .and_then(Path::parent)
            .map(Path::to_path_buf);
        Ok(Self {
            layer: Arc::new(parse(text)?),
            source_path,
            asset_root,
            named_frames: BTreeSet::new(),
        })
    }

    /// A USD layer's text whose relative files resolve under `asset_root`, as the Python wrapper of a Rust hardware module sends it.
    pub fn from_layer_in(text: &str, asset_root: Option<&Path>) -> Result<Self> {
        let asset_root = asset_root.map(absolute);
        Ok(Self {
            layer: Arc::new(parse(text)?),
            source_path: None,
            asset_root,
            named_frames: BTreeSet::new(),
        })
    }

    /// Where the layer came from, for what a report calls it.
    pub fn source_path(&self) -> Option<&Path> {
        self.source_path.as_deref()
    }

    /// Where the layer's relative asset paths resolve from.
    pub fn asset_root(&self) -> Option<&Path> {
        self.asset_root.as_deref()
    }

    pub(crate) fn layer(&self) -> &Data {
        &self.layer
    }

    pub(crate) fn with_layer(&self, layer: Data) -> Self {
        Self {
            layer: Arc::new(layer),
            ..self.clone()
        }
    }

    /// The layer as USDA text.
    pub fn usda(&self) -> Result<String> {
        layers::export(&self.layer).map_err(failed("exporting the USD"))
    }

    /// This USD with each prim at `paths` a tf frame as well, on the nearest frame above it: a prim its hardware names, such as a mount.
    pub fn with_named_frames<'a>(&self, paths: impl IntoIterator<Item = &'a str>) -> Self {
        let mut named = self.named_frames.clone();
        named.extend(paths.into_iter().map(str::to_string));
        Self {
            named_frames: named,
            ..self.clone()
        }
    }

    /// This USD with each prim naming files declaring their sha256 (files_version): `hashes` (file path, absolute or relative to the USD -> sha256) where given, else each file's own.
    pub fn with_hashes(&self, hashes: &BTreeMap<String, String>) -> Result<Self> {
        let root = match &self.asset_root {
            Some(root) => root.clone(),
            None => absolute(Path::new(".")),
        };
        let given: BTreeMap<String, String> = hashes
            .iter()
            .map(|(path, sha256)| (normpath(&root.join(path).to_string_lossy()), sha256.clone()))
            .collect();
        skeleton::with_hashes(self, &given)
    }

    /// The layer with its relative asset paths anchored, as the in-memory layer Python opens beside the file reads them.
    pub(crate) fn anchored(&self) -> Result<Data> {
        let mut layer = (*self.layer).clone();
        if let Some(root) = &self.asset_root {
            rename_assets(&mut layer, &mut |asset| {
                let resolved = resolve_asset(Some(root), asset);
                (resolved != asset).then_some(resolved)
            })?;
        }
        Ok(layer)
    }

    /// The composed stage, with the geom and physics schemas registered.
    pub(crate) fn stage(&self) -> Result<usd::Stage> {
        let layer = sdf::Layer::from_shared("hardware", Arc::new(self.anchored()?));
        usd::Stage::builder()
            .schema_registry(openusd_schemas::schema_registry())
            .open_layer(layer)
            .map_err(failed("opening the hardware USD"))
    }

    /// The frame of the USD's top (default) prim, which every other frame is under.
    pub fn top_frame(&self) -> Result<String> {
        let stage = self.stage()?;
        match default_prim(&stage)? {
            Some(prim) => Ok(frame_path(&prim)),
            None => Err(error(
                "the layer declares no defaultPrim, so it has no top frame",
            )),
        }
    }

    /// Every frame of this USD's tf: its frame prims, and any frame an edge names.
    pub fn tf_frames(&self) -> Result<BTreeSet<String>> {
        let stage = self.stage()?;
        let mut frames: BTreeSet<String> = frame_prims(&stage, &self.named_frames)?
            .iter()
            .map(frame_path)
            .collect();
        for (parent, child) in self.tf_edges()? {
            frames.insert(parent);
            frames.insert(child);
        }
        Ok(frames)
    }

    /// Every (parent, child) edge of this USD's tf, static then moving.
    pub fn tf_edges(&self) -> Result<Vec<(String, String)>> {
        let (fixed, moving) = self.joints()?;
        Ok(fixed
            .iter()
            .chain(&moving)
            .map(|joint| (joint.parent.clone(), joint.child.clone()))
            .collect())
    }

    /// The edges that never move: fixed joints, and each frame on its path-parent where no joint holds it.
    pub fn static_transforms(&self) -> Result<Vec<TfEdge>> {
        let (fixed, _) = self.joints()?;
        Ok(fixed
            .into_iter()
            .map(|joint| {
                tf_edge(
                    joint.parent,
                    joint.child,
                    &joint.translation,
                    &joint.rotation,
                )
            })
            .collect())
    }

    /// Where the prim `frame` sits in the frame this USD is mounted on (its default prim's parent).
    pub fn frame_pose(&self, frame: &str) -> Result<Matrix4<f64>> {
        let stage = self.stage()?;
        let prim = stage
            .prim(format!("/{frame}").as_str())
            .map_err(failed("reading a frame's prim"))?;
        let xformable = prim.is_valid().map_err(failed("reading a frame's prim"))?
            && prim
                .is_a("Xformable")
                .map_err(failed("reading a frame's prim"))?;
        if !xformable {
            return Err(error(format!(
                "{frame} is not a transformable prim of this USD"
            )));
        }
        let world = XformCache::default()
            .local_to_world_transform(&prim)
            .map_err(failed("reading a frame's pose"))?;
        Ok(matrix_of(&world))
    }

    /// The fixed joints (USD fixed joints, then the prim edges no joint holds), and the moving ones.
    fn joints(&self) -> Result<(Vec<super::joints::Joint>, Vec<super::joints::Joint>)> {
        let stage = self.stage()?;
        let joints = usd_joints(&stage)?;
        // A floating or planar joint's child keeps its rest pose here; what moves it (odometry) is another parent.
        let jointed: BTreeSet<String> = joints
            .iter()
            .filter(|joint| joint.motion != Motion::Unposable)
            .map(|joint| joint.child.clone())
            .collect();
        let mut fixed: Vec<_> = joints
            .iter()
            .filter(|joint| joint.motion == Motion::Fixed)
            .cloned()
            .collect();
        let moving: Vec<_> = joints
            .iter()
            .filter(|joint| joint.motion == Motion::Moving)
            .cloned()
            .collect();
        for (parent, child, transform) in frame_edges(&stage, &self.named_frames)? {
            if jointed.contains(&child) {
                continue;
            }
            let (translation, rotation) = placement(&transform);
            fixed.push(super::joints::Joint {
                motion: Motion::Fixed,
                parent,
                child,
                translation,
                rotation,
                moving: None,
            });
        }
        Ok((fixed, moving))
    }

    /// Every way this USD is not a skeleton USD, each saying what to change (usd_skeleton_problems).
    pub fn skeleton_problems(&self) -> Result<Vec<String>> {
        skeleton::problems(self)
    }

    /// The report of `problems` a failed skeleton check raises with.
    pub fn skeleton_report(&self, problems: &[String]) -> String {
        skeleton::report(self, problems)
    }
}

/// A hardware's moving joints between frame ids, posed from joint positions.
#[derive(Clone, Debug)]
pub struct JointPoser {
    joints: Vec<PosedJoint>,
}

#[derive(Clone, Debug)]
struct PosedJoint {
    name: String,
    parent: String,
    child: String,
    translation: Vector3<f64>,
    rotation: UnitQuaternion<f64>,
    axis: Unit<Vector3<f64>>,
    prismatic: bool,
    /// (leader, gearing, offset): it sits where position + gearing * leader + offset = 0.
    mimic: Option<(String, f64, f64)>,
}

impl JointPoser {
    /// The edges of the joints `names` gives positions for (rad or m), and of the joints that follow them.
    pub fn pose(&self, names: &[String], positions: &[f64]) -> Vec<TfEdge> {
        let position_of = |name: &str| {
            names
                .iter()
                .position(|n| n == name)
                .and_then(|i| positions.get(i).copied())
        };
        let mut edges = Vec::new();
        for joint in &self.joints {
            let position = match &joint.mimic {
                Some((leader, gearing, offset)) => {
                    position_of(leader).map(|q| -(gearing * q + offset))
                }
                None => position_of(&joint.name),
            };
            let Some(position) = position else { continue };
            let (translation, rotation) = if joint.prismatic {
                (
                    joint.translation + joint.rotation * (joint.axis.into_inner() * position),
                    joint.rotation,
                )
            } else {
                (
                    joint.translation,
                    joint.rotation * UnitQuaternion::from_axis_angle(&joint.axis, position),
                )
            };
            edges.push(tf_edge(
                joint.parent.clone(),
                joint.child.clone(),
                &translation,
                &rotation,
            ));
        }
        edges
    }
}

/// A HardwareModule's USD and config: what it names its frames, the edges it publishes and the files it provides.
#[derive(Clone, Debug)]
pub struct Hardware {
    /// This hardware alone (sensors mount on with their own USD).
    pub usd: HardwareUsd,
    /// The sha256 of files usd names (path, absolute or relative to it -> sha256), declared on their prims before it is checked and provided.
    pub usd_hashes: BTreeMap<String, String>,
    /// Role -> frame path (tf_frames_local), in declaration order: the first role naming a frame is its name.
    pub tf_frames_local: Vec<(String, String)>,
    /// Mount name -> frame path, in declaration order, as `Mounts.roles()` gives them.
    pub mounts: Vec<(String, String)>,
    /// The module's namespace: every frame id is under it.
    pub namespace: String,
    /// The name of the mount this sits on; None for the hardware everything mounts to.
    pub attached_to: Option<String>,
}

impl Hardware {
    /// Its USD, with the prims its mounts and tf_frames_local name as tf frames.
    pub fn tf_usd(&self) -> HardwareUsd {
        let named = self
            .tf_frames_local
            .iter()
            .chain(&self.mounts)
            .map(|(_, frame)| frame.as_str());
        self.usd.with_named_frames(named)
    }

    /// Each of the USD's tf frames -> its name on tf: its mount's name, else the first role naming it, else its prim path.
    pub fn frame_names(&self) -> Result<BTreeMap<String, String>> {
        let mut names: BTreeMap<String, String> = self
            .tf_usd()
            .tf_frames()?
            .into_iter()
            .map(|frame| (frame.clone(), frame))
            .collect();
        let mut named = BTreeSet::new();
        for (role, frame) in self.mounts.iter().chain(&self.tf_frames_local) {
            if named.insert(frame.clone()) {
                names.insert(frame.clone(), role.clone());
            }
        }
        Ok(names)
    }

    /// Each USD frame path, mount name and role -> its tf frame id: the frame's name under the namespace.
    pub fn frame_ids(&self) -> Result<BTreeMap<String, String>> {
        let names = self.frame_names()?;
        let mut keyed = names.clone();
        for (role, frame) in self.mounts.iter().chain(&self.tf_frames_local) {
            let name = names.get(frame).cloned().unwrap_or_else(|| frame.clone());
            keyed.insert(role.clone(), name);
        }
        Ok(keyed
            .into_iter()
            .map(|(key, name)| {
                let id = if self.namespace.is_empty() {
                    name
                } else {
                    format!("{}/{name}", self.namespace)
                };
                (key, id)
            })
            .collect())
    }

    /// The edges that never move (the USD's static ones and the mount), between frame ids: what HardwareModule publishes on tf_static at start.
    pub fn static_edges(&self) -> Result<Vec<TfEdge>> {
        let frames = self.frame_ids()?;
        let id = |frame: &str| {
            frames
                .get(frame)
                .cloned()
                .ok_or_else(|| error(format!("{frame:?} has no frame id")))
        };
        let mut edges = Vec::new();
        for edge in self.tf_usd().static_transforms()? {
            edges.push(TfEdge {
                parent: id(&edge.parent)?,
                child: id(&edge.child)?,
                ..edge
            });
        }
        if let Some(mount) = self.mount_edge()? {
            edges.push(mount);
        }
        Ok(edges)
    }

    /// The moving joints `owned` names (by prim name) and those that mimic them, between frame ids, named as joint_state names them: the joint prim's name under the namespace.
    pub fn joint_poser(&self, owned: &[String]) -> Result<JointPoser> {
        let frames = self.frame_ids()?;
        let id = |frame: &str| {
            frames
                .get(frame)
                .cloned()
                .ok_or_else(|| error(format!("{frame:?} has no frame id")))
        };
        let named = |name: &str| {
            if self.namespace.is_empty() {
                name.to_string()
            } else {
                format!("{}/{name}", self.namespace)
            }
        };
        let (_, moving) = self.tf_usd().joints()?;
        let mut joints = Vec::new();
        for joint in moving {
            let Some(how) = joint.moving else { continue };
            let leader = how.mimic.as_ref().map_or(&how.name, |m| &m.leader);
            if !owned.contains(&how.name) && !owned.contains(leader) {
                continue;
            }
            joints.push(PosedJoint {
                name: named(&how.name),
                parent: id(&joint.parent)?,
                child: id(&joint.child)?,
                translation: joint.translation,
                rotation: joint.rotation,
                axis: how.axis,
                prismatic: how.prismatic,
                mimic: how.mimic.map(|m| (named(&m.leader), m.gearing, m.offset)),
            });
        }
        Ok(JointPoser { joints })
    }

    /// The mount edge, namespace -> top frame, where the top prim's own transform puts it; None when not attached.
    pub fn mount_edge(&self) -> Result<Option<TfEdge>> {
        if self.attached_to.is_none() {
            return Ok(None);
        }
        let top = self.usd.top_frame()?;
        let pose = self.usd.frame_pose(&top)?;
        let (translation, rotation) = placement(&pose);
        let child = self.frame_ids()?.get(&top).cloned().unwrap_or(top);
        Ok(Some(tf_edge(
            self.namespace.clone(),
            child,
            &translation,
            &rotation,
        )))
    }

    /// Its USD as provided and checked: with usd_hashes declared on their prims, if any are given.
    pub fn base_usd(&self) -> Result<HardwareUsd> {
        if self.usd_hashes.is_empty() {
            return Ok(self.usd.clone());
        }
        self.usd.with_hashes(&self.usd_hashes)
    }

    /// Every way its USD (with usd_hashes) is not a skeleton USD; a HardwareModule provides no file until this is empty.
    pub fn skeleton_problems(&self) -> Result<Vec<String>> {
        self.base_usd()?.skeleton_problems()
    }

    /// The report a failed skeleton check raises with, naming the USD as configured.
    pub fn skeleton_report(&self, problems: &[String]) -> String {
        self.usd.skeleton_report(problems)
    }

    /// What it provides: its USD under its namespace as root.usda, frames named, and every file it reaches.
    pub fn files(&self) -> Result<HardwareFiles> {
        let frames = self.frame_ids()?;
        let renamed: Vec<(String, String)> = self
            .frame_names()?
            .into_iter()
            .filter(|(frame, name)| frame != name)
            .map(|(frame, _)| {
                let id = frames[&frame].clone();
                (frame, id)
            })
            .collect();
        HardwareFiles::build(&self.base_usd()?, &self.namespace, &renamed)
    }
}

fn absolute(path: &Path) -> PathBuf {
    if path.is_absolute() {
        return path.to_path_buf();
    }
    let joined = std::env::current_dir()
        .map(|cwd| cwd.join(path))
        .unwrap_or_else(|_| path.to_path_buf());
    PathBuf::from(normpath(&joined.to_string_lossy()))
}

fn parse(text: &str) -> Result<Data> {
    layers::parse(text.as_bytes(), "").map_err(failed("the USD is not a layer openusd can read"))
}

/// The tf frame a prim carries: its path without the leading '/'.
pub(crate) fn frame_path(prim: &usd::Prim) -> String {
    prim.path().as_str().trim_start_matches('/').to_string()
}

/// Every prim a default traversal visits (active, loaded, defined, not abstract), parents before children.
pub(crate) fn prims(stage: &usd::Stage) -> Result<Vec<usd::Prim>> {
    let mut paths = Vec::new();
    stage
        .traverse(usd::PrimPredicate::DEFAULT, |path| paths.push(path.clone()))
        .map_err(failed("traversing the USD"))?;
    paths
        .into_iter()
        .map(|path| stage.prim(path).map_err(failed("traversing the USD")))
        .collect()
}

/// A Gf (row-vector) matrix as a column-vector nalgebra matrix.
pub(crate) fn matrix_of(matrix: &gf::Mat4d) -> Matrix4<f64> {
    Matrix4::from_row_slice(&matrix.0).transpose()
}

/// A transform's translation and rotation, its scale and shear left out (USD's RemoveScaleShear).
pub(crate) fn placement(transform: &Matrix4<f64>) -> (Vector3<f64>, UnitQuaternion<f64>) {
    // Column-major storage of a column-vector matrix is Gf's row-major row-vector layout.
    let mut entries = [0.0; 16];
    entries.copy_from_slice(transform.as_slice());
    let rigid = gf::Mat4d(entries).remove_scale_shear();
    let t = rigid.extract_translation();
    let q = rigid.extract_rotation_quat();
    (
        Vector3::new(t.x, t.y, t.z),
        UnitQuaternion::from_quaternion(Quaternion::new(q.w, q.x, q.y, q.z)),
    )
}

/// An edge with its rotation as x, y, z, w, w >= 0 (else the first nonzero of x, y, z positive), as scipy's canonical quaternion.
pub(crate) fn tf_edge(
    parent: String,
    child: String,
    translation: &Vector3<f64>,
    rotation: &UnitQuaternion<f64>,
) -> TfEdge {
    let q = rotation.quaternion();
    let mut xyzw = [q.i, q.j, q.k, q.w];
    let first_nonzero = xyzw[..3]
        .iter()
        .find(|value| **value != 0.0)
        .copied()
        .unwrap_or(0.0);
    if xyzw[3] < 0.0 || (xyzw[3] == 0.0 && first_nonzero < 0.0) {
        xyzw = xyzw.map(|value| -value);
    }
    TfEdge {
        parent,
        child,
        translation: [translation.x, translation.y, translation.z],
        rotation: xyzw.map(|value| value + 0.0),
    }
}

/// Every prim that carries a frame, parents before children: each rigid body and the prims above it, each joint's bodies, each spawn point, each prim a DimosFramesAPI rel names, and each prim path `named`.
fn frame_prims(stage: &usd::Stage, named: &BTreeSet<String>) -> Result<Vec<usd::Prim>> {
    let mut framed: BTreeSet<String> = named.iter().map(|path| format!("/{path}")).collect();
    if let Some(top) = default_prim(stage)? {
        framed.insert(top.path().as_str().to_string());
    }
    let all = prims(stage)?;
    let mut bodies = Vec::new();
    for prim in &all {
        if prim
            .has_api_schema(RIGID_BODY_API)
            .map_err(failed("reading a prim's schemas"))?
        {
            bodies.push(prim.clone());
        } else if prim
            .is_a("PhysicsJoint")
            .map_err(failed("reading a prim's schemas"))?
        {
            // A joint's bodies are frames even when static (no RigidBodyAPI): the joint is an edge between them.
            for relationship in ["physics:body0", "physics:body1"] {
                for target in prim
                    .relationship(relationship)
                    .targets()
                    .map_err(failed("reading a prim's schemas"))?
                {
                    bodies.push(
                        stage
                            .prim(target)
                            .map_err(failed("reading a prim's schemas"))?,
                    );
                }
            }
        } else if prim
            .has_api_schema(SPAWN_API)
            .map_err(failed("reading a prim's schemas"))?
        {
            framed.insert(prim.path().as_str().to_string());
        }
        if prim
            .has_api_schema(FRAMES_API)
            .map_err(failed("reading a prim's schemas"))?
        {
            for relationship in prim
                .relationships()
                .map_err(failed("reading a prim's schemas"))?
            {
                if relationship.name().starts_with(FRAME_REL) {
                    framed.extend(
                        relationship
                            .targets()
                            .map_err(failed("reading a prim's schemas"))?
                            .iter()
                            .map(|path| path.as_str().to_string()),
                    );
                }
            }
        }
    }
    for body in bodies {
        let mut prim = Some(body);
        while let Some(at) = prim {
            if at.path().is_abs_root()
                || !at.is_valid().map_err(failed("reading a prim's schemas"))?
            {
                break;
            }
            framed.insert(at.path().as_str().to_string());
            prim = at.parent();
        }
    }
    Ok(all
        .into_iter()
        .filter(|prim| framed.contains(prim.path().as_str()))
        .collect())
}

/// Every frame's (parent, frame, transform): the nearest frame above it, and where the prims between put it.
fn frame_edges(
    stage: &usd::Stage,
    named: &BTreeSet<String>,
) -> Result<Vec<(String, String, Matrix4<f64>)>> {
    let framed = frame_prims(stage, named)?;
    let paths: BTreeSet<&str> = framed.iter().map(|prim| prim.path().as_str()).collect();
    let mut cache = XformCache::default();
    let mut edges = Vec::new();
    for prim in &framed {
        let direct = prim.parent();
        let mut parent = direct.clone();
        while let Some(above) = &parent {
            if paths.contains(above.path().as_str()) {
                break;
            }
            parent = above.parent();
        }
        let Some(parent) = parent else {
            continue;
        };
        let local = if Some(&parent) == direct.as_ref() {
            match Xformable::from_prim(prim.clone())
                .map_err(failed("reading a prim's transform"))?
            {
                Some(xformable) => matrix_of(
                    &xformable
                        .local_transform(None)
                        .map_err(failed("reading a prim's transform"))?,
                ),
                None => Matrix4::identity(),
            }
        } else {
            matrix_of(
                &cache
                    .relative_transform(prim, &parent)
                    .map_err(failed("reading a prim's transform"))?
                    .0,
            )
        };
        edges.push((frame_path(&parent), frame_path(prim), local));
    }
    Ok(edges)
}

#[cfg(test)]
mod tests {
    use dimos_module::nalgebra::{Matrix4, UnitQuaternion, Vector3};

    use super::placement;

    #[test]
    fn a_half_turn_with_scale_keeps_its_rotation_and_translation() {
        for axis in [Vector3::x_axis(), Vector3::y_axis(), Vector3::z_axis()] {
            let turn = UnitQuaternion::from_axis_angle(&axis, std::f64::consts::PI);
            let translation = Vector3::new(1.0, -2.0, 3.0);
            let scale = Matrix4::new_nonuniform_scaling(&Vector3::new(2.0, 3.0, 0.5));
            let transform = Matrix4::new_translation(&translation) * turn.to_homogeneous() * scale;
            let (got_translation, got_rotation) = placement(&transform);
            assert!((got_translation - translation).norm() < 1e-12);
            assert!(
                got_rotation.angle_to(&turn) < 1e-9,
                "{axis:?}: {got_rotation:?}"
            );
        }
    }

    // A base, an arm link turning about z, and a finger following the arm joint backwards (gearing 1: finger = -arm).
    const TWO_JOINTS: &str = r#"#usda 1.0
(
    defaultPrim = "bot"
)

def Xform "bot"
{
    def Xform "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "finger" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsRevoluteJoint "arm_joint"
    {
        uniform token physics:axis = "Z"
        rel physics:body0 = </bot/base>
        rel physics:body1 = </bot/link>
        point3f physics:localPos0 = (0, 0, 1)
    }
    def PhysicsRevoluteJoint "finger_joint" (prepend apiSchemas = ["PhysxMimicJointAPI:rotX"])
    {
        uniform token physics:axis = "X"
        rel physics:body0 = </bot/link>
        rel physics:body1 = </bot/finger>
        point3f physics:localPos0 = (0.5, 0, 0)
        rel physxMimicJoint:rotX:referenceJoint = </bot/arm_joint>
        float physxMimicJoint:rotX:gearing = 1
        float physxMimicJoint:rotX:offset = 0
    }
}
"#;

    #[test]
    fn a_mimic_needs_an_independent_moving_leader() {
        for target in ["missing", "finger_joint"] {
            let layer = TWO_JOINTS.replace("</bot/arm_joint>", &format!("</bot/{target}>"));
            let usd = super::HardwareUsd::from_layer(&layer, None).unwrap();
            let error = usd.joints().unwrap_err().to_string();
            assert!(error.contains("mimic") && error.contains(target), "{error}");
        }
    }

    #[test]
    fn joints_pose_from_their_positions_and_followers_follow() {
        let hardware = super::Hardware {
            usd: super::HardwareUsd::from_layer(TWO_JOINTS, None).unwrap(),
            usd_hashes: Default::default(),
            tf_frames_local: vec![],
            mounts: vec![],
            namespace: "arm".into(),
            attached_to: None,
        };
        let poser = hardware.joint_poser(&["arm_joint".to_string()]).unwrap();
        // Naming no joint poses none, even from a reading of all of them.
        assert!(hardware
            .joint_poser(&[])
            .unwrap()
            .pose(&["arm/arm_joint".to_string()], &[1.0])
            .is_empty());
        let edges = poser.pose(
            &["arm/arm_joint".to_string()],
            &[std::f64::consts::FRAC_PI_2],
        );
        assert_eq!(edges.len(), 2);
        let arm = edges.iter().find(|e| e.child == "arm/bot/link").unwrap();
        assert_eq!(arm.parent, "arm/bot/base");
        assert!((arm.translation[2] - 1.0).abs() < 1e-9);
        // A quarter turn about z: x, y, z, w = 0, 0, sin(pi/4), cos(pi/4).
        assert!((arm.rotation[2] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-6);
        let finger = edges.iter().find(|e| e.child == "arm/bot/finger").unwrap();
        // The follower turns the other way about x by the same angle.
        assert!((finger.rotation[0] + std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-6);
        // A reading naming neither joint poses nothing.
        assert!(poser.pose(&["arm/other".to_string()], &[1.0]).is_empty());
    }
}

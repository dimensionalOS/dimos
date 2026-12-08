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

//! A served hardware USD's moving joints (UsdPhysics revolute and prismatic, PhysX mimic followers), posed from joint positions into tf edges between the frame ids the hardware module publishes.

use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

use dimos_module::nalgebra::{Isometry3, Quaternion, Translation3, Unit, UnitQuaternion, Vector3};
use dimos_usd::layers;
use openusd::{gf, sdf, usd};
use openusd_schemas::physics::{self, desc, JointAxis};

/// The attribute a hardware part's top prim names its namespace with (DimosFramesAPI).
const NAMESPACE_ATTRIBUTE: &str = "dimos:namespace";

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Motion {
    Revolute,
    Prismatic,
}

/// A joint that follows another: it sits where position + gearing * leader + offset = 0 (PhysxMimicJointAPI).
#[derive(Debug, Clone, PartialEq)]
pub struct Mimic {
    pub leader: String,
    pub gearing: f64,
    pub offset: f64,
}

/// One moving joint: the edge parent -> child is `origin` then `motion` along `axis` (in the child's frame) by its position.
#[derive(Debug, Clone)]
pub struct Joint {
    /// Its name on joint_state: its prim name under its hardware's namespace.
    pub name: String,
    pub parent: String,
    pub child: String,
    pub origin: Isometry3<f64>,
    pub axis: Unit<Vector3<f64>>,
    pub motion: Motion,
    pub mimic: Option<Mimic>,
}

impl Joint {
    /// The parent -> child edge at `position` (rad or m).
    pub fn edge(&self, position: f64) -> Isometry3<f64> {
        let moved = match self.motion {
            Motion::Revolute => Isometry3::from_parts(
                Translation3::identity(),
                UnitQuaternion::from_axis_angle(&self.axis, position),
            ),
            Motion::Prismatic => Isometry3::from_parts(
                Translation3::from(self.axis.into_inner() * position),
                UnitQuaternion::identity(),
            ),
        };
        self.origin * moved
    }
}

/// One posed edge.
#[derive(Debug, Clone)]
pub struct Edge {
    pub parent: String,
    pub child: String,
    pub pose: Isometry3<f64>,
}

/// The moving joints of every hardware USD received, by name.
#[derive(Debug, Clone, Default)]
pub struct Kinematics {
    joints: BTreeMap<String, Joint>,
}

impl Kinematics {
    /// Add (or replace) the joints of one served hardware USD.
    pub fn add_served_usd(&mut self, text: &str) -> Result<usize, String> {
        let joints = served_joints(text)?;
        let count = joints.len();
        for joint in joints {
            self.joints.insert(joint.name.clone(), joint);
        }
        Ok(count)
    }

    pub fn is_empty(&self) -> bool {
        self.joints.is_empty()
    }

    /// The edges of the joints `positions` names, and of the joints that follow them.
    pub fn pose(&self, positions: &HashMap<String, f64>) -> Vec<Edge> {
        let mut edges = Vec::new();
        for joint in self.joints.values() {
            let position = match &joint.mimic {
                Some(mimic) => positions
                    .get(&mimic.leader)
                    .map(|leader| -(mimic.gearing * leader + mimic.offset)),
                None => positions.get(&joint.name).copied(),
            };
            if let Some(position) = position {
                edges.push(Edge {
                    parent: joint.parent.clone(),
                    child: joint.child.clone(),
                    pose: joint.edge(position),
                });
            }
        }
        edges
    }
}

/// The moving joints of a USD as a HardwareModule serves it (its prims under its namespace, its frames named by DimosFramesAPI).
pub fn served_joints(text: &str) -> Result<Vec<Joint>, String> {
    let data =
        layers::parse(text.as_bytes(), "").map_err(|e| format!("the USD does not parse: {e}"))?;
    let frame_of: HashMap<String, String> = layers::world_frame_prims(&data)
        .map_err(|e| format!("the USD's frames: {e}"))?
        .into_iter()
        .map(|(frame, path)| (path.as_str().to_string(), frame))
        .collect();
    let layer = sdf::Layer::from_shared("hardware", Arc::new(data));
    let stage = usd::Stage::builder()
        .schema_registry(openusd_schemas::schema_registry())
        .open_layer(layer)
        .map_err(|e| format!("opening the USD: {e}"))?;
    let options = physics::ParseOptions {
        include: vec![sdf::Path::abs_root()],
        ..Default::default()
    };
    let parsed =
        physics::parse(&stage, &options).map_err(|e| format!("reading the USD's joints: {e}"))?;
    let mut joints = Vec::new();
    for joint in parsed
        .joints
        .iter()
        .filter(|j| !j.exclude_from_articulation)
    {
        let (motion, axis) = match joint.kind {
            desc::JointKind::Revolute { axis, .. } => (Motion::Revolute, axis),
            desc::JointKind::Prismatic { axis, .. } => (Motion::Prismatic, axis),
            _ => continue,
        };
        let path = joint.path.as_str();
        let frame = |body: &Option<sdf::Path>| -> Result<String, String> {
            let body = body
                .as_ref()
                .ok_or_else(|| format!("{path} does not name both bodies"))?;
            frame_of
                .get(body.as_str())
                .cloned()
                .ok_or_else(|| format!("{path}'s body {body} is no tf frame"))
        };
        let pos1 = vector_of(&joint.local_pos1);
        if pos1 != Vector3::zeros() {
            return Err(format!(
                "{path} sits off its child's origin, which a joint position cannot pose"
            ));
        }
        let rot0 = rotation_of(&joint.local_rot0);
        let rot1 = rotation_of(&joint.local_rot1);
        let prim = stage
            .prim(joint.path.clone())
            .map_err(|e| format!("reading {path}: {e}"))?;
        let name = joint.path.name().unwrap_or_default().to_string();
        joints.push(Joint {
            name: under_namespace(&namespace_of(&stage, &joint.path)?, &name),
            parent: frame(&joint.body0)?,
            child: frame(&joint.body1)?,
            origin: Isometry3::from_parts(
                Translation3::from(vector_of(&joint.local_pos0)),
                rot0 * rot1.inverse(),
            ),
            axis: Unit::new_normalize(rot1 * axis_vector(axis)),
            motion,
            mimic: mimic_of(&stage, &prim, axis)?,
        });
    }
    Ok(joints)
}

/// The namespace of the hardware part holding `path`: the nearest ancestor's `dimos:namespace`, else "".
fn namespace_of(stage: &usd::Stage, path: &sdf::Path) -> Result<String, String> {
    let mut at = path.parent();
    while let Some(prim_path) = at.filter(|p| *p != sdf::Path::abs_root()) {
        let prim = stage
            .prim(prim_path.clone())
            .map_err(|e| format!("reading {prim_path}: {e}"))?;
        if let Ok(Some(namespace)) = prim.attribute(NAMESPACE_ATTRIBUTE).get::<String>() {
            return Ok(namespace);
        }
        at = prim_path.parent();
    }
    Ok(String::new())
}

fn under_namespace(namespace: &str, name: &str) -> String {
    if namespace.is_empty() {
        name.to_string()
    } else {
        format!("{namespace}/{name}")
    }
}

/// A PhysxMimicJointAPI instance on the joint's own axis, if it has one.
fn mimic_of(
    stage: &usd::Stage,
    prim: &usd::Prim,
    axis: JointAxis,
) -> Result<Option<Mimic>, String> {
    let instance = format!("physxMimicJoint:rot{}", axis.as_token());
    let leaders = prim
        .relationship(format!("{instance}:referenceJoint"))
        .targets()
        .map_err(|e| format!("reading {}'s mimic: {e}", prim.path()))?;
    let Some(leader) = leaders.first() else {
        return Ok(None);
    };
    let number = |field: &str| -> Result<f64, String> {
        prim.attribute(format!("{instance}:{field}"))
            .get::<f32>()
            .map_err(|e| format!("reading {}'s mimic {field}: {e}", prim.path()))
            .map(|value| value.unwrap_or(0.0) as f64)
    };
    let name = leader.name().unwrap_or_default().to_string();
    Ok(Some(Mimic {
        leader: under_namespace(&namespace_of(stage, leader)?, &name),
        gearing: number("gearing")?,
        offset: number("offset")?,
    }))
}

fn axis_vector(axis: JointAxis) -> Vector3<f64> {
    match axis {
        JointAxis::X => Vector3::x(),
        JointAxis::Y => Vector3::y(),
        JointAxis::Z => Vector3::z(),
    }
}

fn rotation_of(q: &gf::Quatf) -> UnitQuaternion<f64> {
    UnitQuaternion::from_quaternion(Quaternion::new(
        q.w as f64, q.x as f64, q.y as f64, q.z as f64,
    ))
}

fn vector_of(v: &gf::Vec3f) -> Vector3<f64> {
    Vector3::new(v.x as f64, v.y as f64, v.z as f64)
}

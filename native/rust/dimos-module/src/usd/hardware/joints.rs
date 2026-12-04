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

//! A USD's kinematics read off its UsdPhysics joints: each joint, and the fixed joints its nested bodies imply (usd_utils/joints.py).

use std::collections::BTreeSet;

use nalgebra::{Matrix4, UnitQuaternion, Vector3};
use openusd::{gf, usd, vt};
use openusd_schemas::geom::{XformOpKind, Xformable, XformableExt};

use super::model::{frame_path, matrix_of, placement, prims, RIGID_BODY_API};
use super::{error, failed, Result};

/// Whether a joint has one position, and whether that is fixed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Motion {
    Fixed,
    /// Revolute, continuous or prismatic: one position, which moves.
    Moving,
    /// Floating or planar: no single position, what moves its child (odometry) is another parent.
    Unposable,
}

/// One parent -> child joint, placed where it puts the child at its zero.
#[derive(Clone, Debug)]
pub(crate) struct Joint {
    pub motion: Motion,
    pub parent: String,
    pub child: String,
    pub translation: Vector3<f64>,
    pub rotation: UnitQuaternion<f64>,
}

/// Every joint of the stage, then a fixed joint for each nested body no joint holds.
pub(crate) fn usd_joints(stage: &usd::Stage) -> Result<Vec<Joint>> {
    let all = prims(stage)?;
    let mut links = Vec::new();
    let mut joint_prims = Vec::new();
    for prim in &all {
        if prim
            .has_api_schema(RIGID_BODY_API)
            .map_err(failed("reading a prim's schemas"))?
        {
            links.push(prim.clone());
        }
        if prim
            .is_a("PhysicsJoint")
            .map_err(failed("reading a prim's type"))?
        {
            joint_prims.push(prim.clone());
        }
    }
    let world = default_prim(stage)?;
    // Every name the layer already uses: a frame or joint this reader adds must not take one.
    let mut taken: BTreeSet<String> = links.iter().map(frame_path).collect();
    for prim in &joint_prims {
        taken.insert(frame_name(prim)?);
    }
    let mut joints = Vec::new();
    for prim in &joint_prims {
        joints.extend(joints_of(prim, &mut taken, world.as_ref())?);
    }
    let nested = nested_fixed_joints(&links, &joints, &mut taken)?;
    joints.extend(nested);
    Ok(joints)
}

pub(crate) fn default_prim(stage: &usd::Stage) -> Result<Option<usd::Prim>> {
    let Some(name) = stage.default_prim() else {
        return Ok(None);
    };
    let path = if name.as_str().starts_with('/') {
        name.as_str().to_string()
    } else {
        format!("/{}", name.as_str())
    };
    let prim = stage
        .prim(path.as_str())
        .map_err(failed("reading the default prim"))?;
    Ok(prim
        .is_valid()
        .map_err(failed("reading the default prim"))?
        .then_some(prim))
}

/// A joint's name: its displayName, else its prim name.
fn frame_name(prim: &usd::Prim) -> Result<String> {
    let display: Option<String> = prim
        .metadata("displayName")
        .map_err(failed("reading a joint's displayName"))?;
    Ok(display
        .filter(|name| !name.is_empty())
        .unwrap_or_else(|| prim.path().name().unwrap_or_default().to_string()))
}

/// `name`, else the first of `name_2`, `name_3`... not taken, which it then takes.
fn unused_name(name: &str, taken: &mut BTreeSet<String>) -> String {
    let chosen = std::iter::once(name.to_string())
        .chain((2..).map(|n| format!("{name}_{n}")))
        .find(|candidate| !taken.contains(candidate))
        .expect("an unbounded sequence of names has one not taken");
    taken.insert(chosen.clone());
    chosen
}

/// The prim a joint's `relationship` (physics:body0 or physics:body1) names first, if it is there.
fn joint_body(prim: &usd::Prim, relationship: &str) -> Result<Option<usd::Prim>> {
    let targets = prim
        .relationship(relationship)
        .targets()
        .map_err(failed("reading a joint's bodies"))?;
    let Some(target) = targets.first() else {
        return Ok(None);
    };
    let body = prim
        .stage()
        .prim(target.clone())
        .map_err(failed("reading a joint's bodies"))?;
    if !body
        .is_valid()
        .map_err(failed("reading a joint's bodies"))?
    {
        tracing::warn!(
            "{} {relationship} points at {target}, which is absent",
            prim.path()
        );
        return Ok(None);
    }
    Ok(Some(body))
}

/// One USD joint as joints whose frame is the child's: itself, plus a fixed joint off its anchor when a moving joint sits off the child's origin.
fn joints_of(
    prim: &usd::Prim,
    taken: &mut BTreeSet<String>,
    world: Option<&usd::Prim>,
) -> Result<Vec<Joint>> {
    // UsdPhysics puts the joint at localPose0 in body0 and localPose1 in body1, so at rest child = parent_from_joint * inv(child_from_joint).
    let named = joint_body(prim, "physics:body0")?;
    let parent = named.as_ref().or(world).map(frame_path);
    let child_prim = joint_body(prim, "physics:body1")?;
    let (Some(parent), Some(child_prim)) = (parent, child_prim) else {
        tracing::warn!(
            "skipping joint {}: it does not name both bodies",
            prim.path()
        );
        return Ok(Vec::new());
    };
    let child = frame_path(&child_prim);
    let type_name = prim.type_name().map_err(failed("reading a joint's type"))?;
    // A plain PhysicsJoint is floating, or planar when locked out of its plane: neither has a single position.
    let motion = match type_name.as_ref().map(|name| name.as_str()) {
        Some("PhysicsRevoluteJoint" | "PhysicsPrismaticJoint") => Motion::Moving,
        Some("PhysicsJoint") => Motion::Unposable,
        _ => Motion::Fixed,
    };
    let rot0 = rotation_of(attribute(prim, "physics:localRot0")?, "physics:localRot0")?;
    let rot1 = rotation_of(attribute(prim, "physics:localRot1")?, "physics:localRot1")?;
    let pos0 = vector_of(attribute(prim, "physics:localPos0")?, "physics:localPos0")?;
    let pos1 = vector_of(attribute(prim, "physics:localPos1")?, "physics:localPos1")?;
    let mut child_rotation = rot0 * rot1.inverse();
    let mut child_xyz = pos0 - child_rotation * pos1;
    if named.is_none() {
        // Fixed to the world: the child's own transform is where it sits.
        (child_xyz, child_rotation) = placement(&pose_in(&child_prim, world)?);
    }
    let name = frame_name(prim)?;
    let anchored = motion != Motion::Fixed && pos1.iter().any(|value| *value != 0.0);
    if !anchored {
        return Ok(vec![Joint {
            motion,
            parent,
            child,
            translation: child_xyz,
            rotation: child_rotation,
        }]);
    }
    let anchor = unused_name(&format!("{name}_anchor"), taken);
    // The anchor's fixed joint takes its name too, as Python names it.
    unused_name(&format!("{name}_anchor_fixed"), taken);
    Ok(vec![
        Joint {
            motion,
            parent,
            child: anchor.clone(),
            translation: child_xyz + child_rotation * pos1,
            rotation: child_rotation,
        },
        Joint {
            motion: Motion::Fixed,
            parent: anchor,
            child,
            translation: -pos1,
            rotation: UnitQuaternion::identity(),
        },
    ])
}

/// A fixed joint for each body nested in another that no joint holds, where its prim puts it.
fn nested_fixed_joints(
    links: &[usd::Prim],
    joints: &[Joint],
    taken: &mut BTreeSet<String>,
) -> Result<Vec<Joint>> {
    let held: BTreeSet<&str> = joints.iter().map(|joint| joint.child.as_str()).collect();
    let mut fixed = Vec::new();
    for prim in links {
        let Some(ancestor) = link_ancestor(prim)? else {
            continue;
        };
        let name = frame_path(prim);
        if held.contains(name.as_str()) {
            continue;
        }
        let (translation, rotation) = placement(&pose_in(prim, Some(&ancestor))?);
        unused_name(
            &format!("{}_fixed", prim.path().name().unwrap_or_default()),
            taken,
        );
        fixed.push(Joint {
            motion: Motion::Fixed,
            parent: frame_path(&ancestor),
            child: name,
            translation,
            rotation,
        });
    }
    Ok(fixed)
}

/// The nearest rigid body above `prim`.
fn link_ancestor(prim: &usd::Prim) -> Result<Option<usd::Prim>> {
    let mut parent = prim.parent();
    while let Some(above) = parent {
        if above.path().is_abs_root() {
            break;
        }
        if above
            .has_api_schema(RIGID_BODY_API)
            .map_err(failed("reading a prim's schemas"))?
        {
            return Ok(Some(above));
        }
        parent = above.parent();
    }
    Ok(None)
}

/// Where a prim sits in `owner` (an ancestor), through every grouping prim between them; its own scale left out.
fn pose_in(prim: &usd::Prim, owner: Option<&usd::Prim>) -> Result<Matrix4<f64>> {
    let mut pose = gf::Mat4d::IDENTITY;
    if let Some(xformable) =
        Xformable::from_prim(prim.clone()).map_err(failed("reading a prim's type"))?
    {
        let (ops, _) = xformable
            .ordered_xform_ops()
            .map_err(failed("reading a prim's transform"))?;
        for op in ops
            .iter()
            .filter(|op| op.kind() != Some(XformOpKind::Scale))
        {
            pose = op
                .transform(None)
                .map_err(failed("reading a prim's transform"))?
                * pose;
        }
    }
    let mut parent = prim.parent();
    while let Some(above) = parent {
        if Some(&above) == owner || above.path().is_abs_root() {
            break;
        }
        if let Some(group) =
            Xformable::from_prim(above.clone()).map_err(failed("reading a prim's type"))?
        {
            pose = pose
                * group
                    .local_transform(None)
                    .map_err(failed("reading a prim's transform"))?;
        }
        parent = above.parent();
    }
    Ok(matrix_of(&pose))
}

fn attribute(prim: &usd::Prim, name: &str) -> Result<Option<vt::Value>> {
    prim.attribute(name)
        .get::<vt::Value>()
        .map_err(failed("reading a joint's pose"))
}

// Unauthored is the identity, as in USD; any other type is an error, not a silent default.
fn rotation_of(value: Option<vt::Value>, name: &str) -> Result<UnitQuaternion<f64>> {
    let (w, x, y, z) = match value {
        None => return Ok(UnitQuaternion::identity()),
        Some(vt::Value::Quatf(q)) => (q.w as f64, q.x as f64, q.y as f64, q.z as f64),
        Some(vt::Value::Quatd(q)) => (q.w, q.x, q.y, q.z),
        Some(vt::Value::Quath(q)) => (q.w.to_f64(), q.x.to_f64(), q.y.to_f64(), q.z.to_f64()),
        Some(other) => return Err(error(format!("{name} is {other:?}, not a quaternion"))),
    };
    Ok(UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
        w, x, y, z,
    )))
}

// Unauthored is the origin, as in USD; any other type is an error, not a silent default.
fn vector_of(value: Option<vt::Value>, name: &str) -> Result<Vector3<f64>> {
    match value {
        None => Ok(Vector3::zeros()),
        Some(vt::Value::Vec3f(v)) => Ok(Vector3::new(v.x as f64, v.y as f64, v.z as f64)),
        Some(vt::Value::Vec3d(v)) => Ok(Vector3::new(v.x, v.y, v.z)),
        Some(vt::Value::Vec3h(v)) => Ok(Vector3::new(v.x.to_f64(), v.y.to_f64(), v.z.to_f64())),
        Some(other) => Err(error(format!("{name} is {other:?}, not a 3-vector"))),
    }
}

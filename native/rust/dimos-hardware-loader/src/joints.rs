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

use dimos_module::nalgebra::{Matrix4, Quaternion, Unit, UnitQuaternion, Vector3};
use openusd::{gf, sdf, usd};
use openusd_schemas::geom::{XformOpKind, Xformable, XformableExt};
use openusd_schemas::physics::{self, desc, JointAxis};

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
    /// How a revolute or prismatic joint moves its child; None for every other edge.
    pub moving: Option<Moving>,
}

/// A joint position's effect: a turn about (or a slide along) `axis`, in the child's frame, by the position.
#[derive(Clone, Debug)]
pub(crate) struct Moving {
    /// Its name (displayName, else prim name): what joint_state calls it, under the hardware's namespace.
    pub name: String,
    pub axis: Unit<Vector3<f64>>,
    pub prismatic: bool,
    pub mimic: Option<Mimic>,
}

/// A joint that follows another (PhysxMimicJointAPI): it sits where position + gearing * leader + offset = 0.
#[derive(Clone, Debug)]
pub(crate) struct Mimic {
    /// The leader joint's name (displayName, else prim name).
    pub leader: String,
    pub gearing: f64,
    pub offset: f64,
}

/// Every joint of the stage, then a fixed joint for each nested body no joint holds.
pub(crate) fn usd_joints(stage: &usd::Stage) -> Result<Vec<Joint>> {
    let mut links = Vec::new();
    for prim in &prims(stage)? {
        if prim
            .has_api_schema(RIGID_BODY_API)
            .map_err(failed("reading a prim's schemas"))?
        {
            links.push(prim.clone());
        }
    }
    let options = physics::ParseOptions {
        include: vec![sdf::Path::abs_root()],
        ..Default::default()
    };
    let parsed = physics::parse(stage, &options).map_err(failed("reading the stage's joints"))?;
    let world = default_prim(stage)?;
    // Every name the layer already uses: a frame or joint this reader adds must not take one.
    let mut taken: BTreeSet<String> = links.iter().map(frame_path).collect();
    // A joint excluded from articulation closes a loop (UsdPhysics), so it is no tf edge.
    let tree_joints: Vec<_> = parsed
        .joints
        .iter()
        .filter(|joint| !joint.exclude_from_articulation)
        .collect();
    let mut joint_prims = Vec::new();
    for joint in &tree_joints {
        let prim = stage
            .prim(joint.path.clone())
            .map_err(failed("reading a joint"))?;
        taken.insert(frame_name(&prim)?);
        joint_prims.push(prim);
    }
    let mut joints = Vec::new();
    for (joint, prim) in tree_joints.iter().zip(&joint_prims) {
        joints.extend(joints_of(joint, prim, &mut taken, world.as_ref())?);
    }
    // Only independent joints have positions in joint_state. A follower cannot lead.
    let moving = joints.iter().filter_map(|joint| joint.moving.as_ref());
    let leaders: BTreeSet<_> = moving
        .clone()
        .filter(|joint| joint.mimic.is_none())
        .map(|joint| &joint.name)
        .collect();
    for joint in moving {
        if let Some(mimic) = &joint.mimic {
            if !leaders.contains(&mimic.leader) {
                return Err(error(format!(
                    "{} cannot mimic {}: expected an independent moving joint",
                    joint.name, mimic.leader
                )));
            }
        }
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

/// A joint's name, as joint_state names it: its displayName, else its prim name.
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
    let mut chosen = name.to_string();
    let mut n = 2;
    while taken.contains(&chosen) {
        chosen = format!("{name}_{n}");
        n += 1;
    }
    taken.insert(chosen.clone());
    chosen
}

/// The prim a joint's body (body0 or body1, as UsdPhysics resolves its relationship) is, if any.
fn joint_body(stage: &usd::Stage, body: Option<&sdf::Path>) -> Result<Option<usd::Prim>> {
    body.map(|path| {
        stage
            .prim(path.clone())
            .map_err(failed("reading a joint's bodies"))
    })
    .transpose()
}

/// One USD joint as joints whose frame is the child's: itself, plus a fixed joint off its anchor when a moving joint sits off the child's origin.
fn joints_of(
    joint: &desc::Joint,
    prim: &usd::Prim,
    taken: &mut BTreeSet<String>,
    world: Option<&usd::Prim>,
) -> Result<Vec<Joint>> {
    // UsdPhysics puts the joint at localPose0 in body0 and localPose1 in body1, so at rest child = parent_from_joint * inv(child_from_joint).
    let stage = prim.stage();
    let named = joint_body(stage, joint.body0.as_ref())?;
    let parent = named.as_ref().or(world).map(frame_path);
    let child_prim = joint_body(stage, joint.body1.as_ref())?;
    let (Some(parent), Some(child_prim)) = (parent, child_prim) else {
        tracing::warn!(
            "skipping joint {}: it does not name both bodies",
            prim.path()
        );
        return Ok(Vec::new());
    };
    let child = frame_path(&child_prim);
    // A plain PhysicsJoint (D6) is floating, or planar when locked out of its plane: neither has a single position.
    let motion = match joint.kind {
        desc::JointKind::Revolute { .. } | desc::JointKind::Prismatic { .. } => Motion::Moving,
        desc::JointKind::D6 { .. } => Motion::Unposable,
        _ => Motion::Fixed,
    };
    let rot0 = rotation_of(&joint.local_rot0);
    let rot1 = rotation_of(&joint.local_rot1);
    let pos0 = vector_of(&joint.local_pos0);
    let pos1 = vector_of(&joint.local_pos1);
    let mut child_rotation = rot0 * rot1.inverse();
    let mut child_xyz = pos0 - child_rotation * pos1;
    if named.is_none() {
        // Fixed to the world: the child's own transform is where it sits.
        (child_xyz, child_rotation) = placement(&pose_in(&child_prim, world)?);
    }
    let name = frame_name(prim)?;
    let moving = moving_of(joint, prim, &rot1)?;
    let anchored = motion != Motion::Fixed && pos1.iter().any(|value| *value != 0.0);
    if !anchored {
        return Ok(vec![Joint {
            motion,
            parent,
            child,
            translation: child_xyz,
            rotation: child_rotation,
            moving,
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
            // The anchor turns with the child's orientation, so the axis reads the same in it.
            moving,
        },
        Joint {
            motion: Motion::Fixed,
            parent: anchor,
            child,
            translation: -pos1,
            rotation: UnitQuaternion::identity(),
            moving: None,
        },
    ])
}

/// How a revolute or prismatic joint moves its child, its axis read in the child's frame (localRot1); None for any other joint.
fn moving_of(
    joint: &desc::Joint,
    prim: &usd::Prim,
    rot1: &UnitQuaternion<f64>,
) -> Result<Option<Moving>> {
    let (axis, prismatic) = match joint.kind {
        desc::JointKind::Revolute { axis, .. } => (axis, false),
        desc::JointKind::Prismatic { axis, .. } => (axis, true),
        _ => return Ok(None),
    };
    let along = match axis {
        JointAxis::X => Vector3::x(),
        JointAxis::Y => Vector3::y(),
        JointAxis::Z => Vector3::z(),
    };
    Ok(Some(Moving {
        name: frame_name(prim)?,
        axis: Unit::new_normalize(rot1 * along),
        prismatic,
        mimic: mimic_of(prim, axis)?,
    }))
}

/// The joint's PhysxMimicJointAPI instance on its own axis, if it has one.
fn mimic_of(prim: &usd::Prim, axis: JointAxis) -> Result<Option<Mimic>> {
    let instance = format!("physxMimicJoint:rot{}", axis.as_token());
    let leaders = prim
        .relationship(format!("{instance}:referenceJoint"))
        .targets()
        .map_err(failed("reading a joint's mimic"))?;
    let Some(leader) = leaders.first() else {
        return Ok(None);
    };
    // Named as joint_state names it, like the follower: its displayName, else its prim name.
    let leader = prim
        .stage()
        .prim(leader.clone())
        .map_err(failed("reading a joint's mimic"))?;
    if !leader
        .is_valid()
        .map_err(failed("reading a joint's mimic"))?
    {
        return Err(error(format!(
            "{} cannot mimic missing joint {}",
            prim.path(),
            leader.path()
        )));
    }
    let number = |field: &str| -> Result<f64> {
        Ok(prim
            .attribute(format!("{instance}:{field}"))
            .get::<f32>()
            .map_err(failed("reading a joint's mimic"))?
            .unwrap_or(0.0) as f64)
    };
    Ok(Some(Mimic {
        leader: frame_name(&leader)?,
        gearing: number("gearing")?,
        offset: number("offset")?,
    }))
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
            moving: None,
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

fn rotation_of(q: &gf::Quatf) -> UnitQuaternion<f64> {
    UnitQuaternion::from_quaternion(Quaternion::new(
        q.w as f64, q.x as f64, q.y as f64, q.z as f64,
    ))
}

fn vector_of(v: &gf::Vec3f) -> Vector3<f64> {
    Vector3::new(v.x as f64, v.y as f64, v.z as f64)
}

#[cfg(test)]
mod tests {
    use super::super::model::HardwareUsd;
    use super::usd_joints;

    #[test]
    fn a_joint_excluded_from_articulation_closes_a_loop_and_is_no_edge() {
        let usd = HardwareUsd::from_layer(
            r#"#usda 1.0
(defaultPrim = "rig")
def Xform "rig" {
    def Xform "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def Xform "mast" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        }
    }
    def Xform "arm" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def PhysicsRevoluteJoint "elbow" {
            uniform token physics:axis = "X"
            rel physics:body0 = </rig/base>
            rel physics:body1 = </rig/arm>
        }
        def PhysicsFixedJoint "closer" {
            bool physics:excludeFromArticulation = 1
            rel physics:body0 = </rig/base/mast>
            rel physics:body1 = </rig/arm>
        }
    }
}
"#,
            None,
        )
        .unwrap();
        let joints = usd_joints(&usd.stage().unwrap()).unwrap();
        let parents: Vec<_> = joints
            .iter()
            .filter(|joint| joint.child == "rig/arm")
            .map(|joint| joint.parent.as_str())
            .collect();
        assert_eq!(parents, ["rig/base"]);
    }
}

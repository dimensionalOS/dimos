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

//! A USD layer's physics (openusd's UsdPhysics parse): rigid bodies' collision prims and the joints between them.

use openusd::{gf, sdf, usd};
use openusd_schemas::geom::Axis;
use openusd_schemas::physics::{self, desc, JointAxis};

use super::shape::Shape;
use super::transform::Transform;
use super::Error;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum JointKind {
    Fixed,
    Revolute,
    Prismatic,
    /// spherical, distance, D6, custom: unsupported when it moves selected geometry
    Unsupported,
}

#[derive(Debug, Clone)]
pub(crate) struct Joint {
    /// last element of the prim path (the name joint states use)
    pub name: String,
    pub type_name: String,
    pub kind: JointKind,
    /// body0 and body1 prim paths
    pub parent: String,
    pub child: String,
    pub origin: Transform,
    /// child body from the joint frame after the motion (localPos1/localRot1, inverted)
    pub child_offset: Transform,
    pub axis: [f64; 3],
}

#[derive(Debug, Clone)]
pub(crate) struct Collision {
    /// owning rigid body's prim path
    pub link: String,
    pub origin: Transform,
    /// Err holds the geometry kind when it is not a supported primitive
    pub shape: Result<Shape, String>,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct Model {
    /// rigid-body prim paths, in traversal order
    pub links: Vec<String>,
    pub joints: Vec<Joint>,
    pub collisions: Vec<Collision>,
}

fn usd_error(error: impl std::fmt::Display) -> Error {
    Error::Usd(error.to_string())
}

fn frame(pos: gf::Vec3f, rot: gf::Quatf) -> Transform {
    let xyzw = [rot.x, rot.y, rot.z, rot.w].map(f64::from);
    Transform::from_translation_quaternion([pos.x, pos.y, pos.z].map(f64::from), xyzw)
}

/// The turn that puts a shape's own z (the cylinder axis) on `axis`.
fn along(axis: &Axis) -> Transform {
    match axis {
        Axis::X => Transform::from_axis_angle([0.0, 1.0, 0.0], std::f64::consts::FRAC_PI_2),
        Axis::Y => Transform::from_axis_angle([1.0, 0.0, 0.0], -std::f64::consts::FRAC_PI_2),
        Axis::Z => Transform::IDENTITY,
    }
}

fn joint_axis(axis: &JointAxis) -> [f64; 3] {
    match axis {
        JointAxis::X => [1.0, 0.0, 0.0],
        JointAxis::Y => [0.0, 1.0, 0.0],
        JointAxis::Z => [0.0, 0.0, 1.0],
    }
}

/// The first word of a Debug print: an enum variant's name.
fn variant(debug: String) -> String {
    debug
        .split([' ', '{', '('])
        .next()
        .unwrap_or("unknown")
        .to_string()
}

/// A collider's shape and the turn onto its axis, or the geometry's kind when unsupported.
fn shape(geometry: &desc::Geometry) -> Result<(Shape, Transform), String> {
    let f = f64::from;
    Ok(match geometry {
        desc::Geometry::Cube { half_extents } => (
            Shape::Box {
                half: [half_extents.x, half_extents.y, half_extents.z].map(|h| f(h).abs()),
            },
            Transform::IDENTITY,
        ),
        desc::Geometry::Cylinder {
            radius,
            half_height,
            axis,
        } => (
            Shape::Cylinder {
                radius: f(*radius),
                half_length: f(*half_height),
            },
            along(axis),
        ),
        desc::Geometry::Capsule {
            radius,
            half_height,
            axis,
        } => (
            Shape::Capsule {
                radius: f(*radius),
                half_length: f(*half_height),
            },
            along(axis),
        ),
        desc::Geometry::Sphere { radius } => {
            (Shape::Sphere { radius: f(*radius) }, Transform::IDENTITY)
        }
        other => return Err(variant(format!("{other:?}"))),
    })
}

/// The last element of a prim path.
pub(crate) fn short_name(path: &str) -> &str {
    path.rsplit('/').next().unwrap_or(path)
}

pub(crate) fn parse(usda: &str) -> Result<Model, Error> {
    let layer =
        sdf::Layer::from_bytes("robot.usda", usda.as_bytes().to_vec()).map_err(usd_error)?;
    let stage = usd::Stage::builder()
        .schema_registry(openusd_schemas::schema_registry())
        .open_layer(layer)
        .map_err(usd_error)?;
    let options = physics::ParseOptions {
        include: vec![sdf::Path::abs_root()],
        ..Default::default()
    };
    let parsed = physics::parse(&stage, &options).map_err(usd_error)?;
    let mut model = Model::default();
    let mut world_from_body = Vec::with_capacity(parsed.rigid_bodies.len());
    for body in &parsed.rigid_bodies {
        model.links.push(body.path.to_string());
        world_from_body.push(frame(body.position, body.rotation));
    }
    for collider in &parsed.shapes {
        // a static collider (no body) is not part of the robot
        let Some(body) = &collider.rigid_body else {
            continue;
        };
        let body_from_collider = frame(collider.local_pos, collider.local_rot);
        let link = body.to_string();
        model.collisions.push(match shape(&collider.geometry) {
            Ok((shape, turn)) if shape.is_valid() => Collision {
                link,
                origin: body_from_collider.then(&turn),
                shape: Ok(shape),
            },
            Ok((shape, _)) => {
                return Err(Error::Usd(format!(
                    "collider {} has a negative or non-finite size: {shape:?}",
                    collider.path
                )))
            }
            Err(geometry) => Collision {
                link,
                origin: body_from_collider,
                shape: Err(geometry),
            },
        });
    }
    for joint in &parsed.joints {
        // a joint to the world places the robot, not its parts
        let (Some(body0), Some(body1)) = (&joint.body0, &joint.body1) else {
            continue;
        };
        let path = joint.path.to_string();
        let name = short_name(&path).to_string();
        if model.joints.iter().any(|j| j.name == name) {
            return Err(Error::Usd(format!("two joints named {name:?}")));
        }
        let (kind, axis) = match &joint.kind {
            desc::JointKind::Revolute { axis, .. } => (JointKind::Revolute, joint_axis(axis)),
            desc::JointKind::Prismatic { axis, .. } => (JointKind::Prismatic, joint_axis(axis)),
            desc::JointKind::Fixed => (JointKind::Fixed, [1.0, 0.0, 0.0]),
            _ => (JointKind::Unsupported, [1.0, 0.0, 0.0]),
        };
        model.joints.push(Joint {
            type_name: variant(format!("{:?}", joint.kind)),
            kind,
            parent: body0.to_string(),
            child: body1.to_string(),
            origin: frame(joint.local_pos0, joint.local_rot0),
            child_offset: frame(joint.local_pos1, joint.local_rot1).inverse(),
            axis,
            name,
        });
    }
    nested_fixed_joints(&mut model, &world_from_body, &parsed.joints);
    Ok(model)
}

/// A fixed joint for each body nested in another that no joint holds, where its prim puts it (as the hardware reader does).
fn nested_fixed_joints(model: &mut Model, world_from_body: &[Transform], joints: &[desc::Joint]) {
    let held: std::collections::HashSet<String> = joints
        .iter()
        .filter_map(|j| j.body1.as_ref().map(|b| b.to_string()))
        .collect();
    for (child, world_from_child) in model.links.iter().zip(world_from_body) {
        if held.contains(child) {
            continue;
        }
        // the nearest rigid body above it: the longest link path that is a prefix of this one
        let Some((parent, world_from_parent)) = model
            .links
            .iter()
            .zip(world_from_body)
            .filter(|(p, _)| child.starts_with(&format!("{p}/")))
            .max_by_key(|(p, _)| p.len())
        else {
            continue;
        };
        let base = format!("{}_fixed", short_name(child));
        let name = std::iter::once(base.clone())
            .chain((2..).map(|n| format!("{base}_{n}")))
            .find(|candidate| model.joints.iter().all(|j| &j.name != candidate))
            .expect("an unbounded sequence of names has one not taken");
        model.joints.push(Joint {
            name,
            type_name: "Fixed".into(),
            kind: JointKind::Fixed,
            parent: parent.clone(),
            child: child.clone(),
            origin: world_from_parent.inverse().then(world_from_child),
            child_offset: Transform::IDENTITY,
            axis: [1.0, 0.0, 0.0],
        });
    }
}

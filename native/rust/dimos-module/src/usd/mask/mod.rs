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

//! Cut or label a robot's own body in point clouds: [`Body::from_usd`] reads the UsdPhysics links, collision prims and joints once, [`Body::pose`] places them at a joint state, and [`mask_cloud`] drops ([`Mode::Filter`]) or labels ([`Mode::Label`]) the points on the body.

#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

mod cloud;
#[allow(clippy::module_inception)]
mod mask;
mod shape;
mod transform;
mod usd;

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

pub use cloud::{
    cloud_labels, cloud_labels_into, mask_cloud, mask_cloud_with_labels, Mode, PointCloud,
    PointField,
};
pub use mask::{BodyMask, JointHistory};
pub use shape::Shape;
pub use transform::Transform;

use shape::PaddedShape;
use usd::JointKind;

/// What goes into the mask besides the USD.
#[derive(Debug, Clone, PartialEq)]
pub struct Options {
    /// Distance (m) around the collision shapes that still counts as the body.
    pub padding_m: f64,
    /// Only these links' shapes, by prim path or by its last element; None takes every link's.
    pub links: Option<Vec<String>>,
}

/// Why a USD could not be loaded, a joint state posed or a cloud masked.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum Error {
    /// Malformed or unreadable USD layer.
    Usd(String),
    /// Padding is negative or not finite.
    Padding(f64),
    /// A selected link the USD has no rigid body for.
    UnknownLink(String),
    /// A selected link's collider that is not a Cube, Cylinder, Capsule or Sphere (link, geometry kind).
    UnsupportedGeometry { link: String, geometry: String },
    /// A spherical, distance or D6 joint that moves selected geometry (joint, kind).
    UnsupportedJoint { joint: String, kind: String },
    /// No (finite) position for a joint that moves selected geometry.
    MissingJoint(String),
    /// The cloud has no field of this name (x, y or z).
    MissingField(&'static str),
    /// The cloud's layout is inconsistent or its x/y/z is not float32/float64.
    BadCloud(String),
    /// Precomputed labels that do not fit the cloud or the body.
    BadLabels(String),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Usd(why) => write!(f, "bad USD: {why}"),
            Error::Padding(padding) => write!(f, "padding must be finite and >= 0, got {padding}"),
            Error::UnknownLink(link) => write!(f, "the USD has no rigid body {link:?}"),
            Error::UnsupportedGeometry { link, geometry } => write!(
                f,
                "link {link:?} has a {geometry} collider; only Cube, Cylinder, Capsule and Sphere are supported (leave the link out of `links`)"
            ),
            Error::UnsupportedJoint { joint, kind } => write!(f, "joint {joint:?} is {kind}, which cannot be posed"),
            Error::MissingJoint(joint) => write!(f, "no position for joint {joint:?}"),
            Error::MissingField(name) => write!(f, "the cloud has no {name:?} field"),
            Error::BadCloud(why) => write!(f, "bad point cloud: {why}"),
            Error::BadLabels(why) => write!(f, "bad labels: {why}"),
        }
    }
}

impl std::error::Error for Error {}

#[derive(Debug, Clone)]
struct Joint {
    name: String,
    kind: JointKind,
    parent: usize,
    child: usize,
    origin: Transform,
    child_offset: Transform,
    axis: [f64; 3],
    /// whether it moves selected geometry (so its position is required)
    needed: bool,
}

/// One labeled link: its index in `links` and its shapes.
#[derive(Debug, Clone)]
struct LabeledLink {
    link: usize,
    shapes: Vec<(Transform, Shape)>,
}

/// A USD's collision shapes per rigid-body link and the joint tree, ready to be posed.
#[derive(Debug, Clone)]
pub struct Body {
    /// rigid-body prim paths, in traversal order
    links: Vec<String>,
    root: usize,
    /// parents before children
    joints: Vec<Joint>,
    /// links that own selected shapes, in traversal order: label k is labeled[k - 1]
    labeled: Vec<LabeledLink>,
    names: Arc<[String]>,
    label_field: Arc<str>,
    padding_m: f64,
}

/// The label field's name for these label names: `["enum",["<name1>",...]]` with JSON string escaping.
pub fn label_field_name(names: &[String]) -> String {
    let mut out = String::from(r#"["enum",["#);
    for (i, name) in names.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push('"');
        for c in name.chars() {
            match c {
                '"' => out.push_str("\\\""),
                '\\' => out.push_str("\\\\"),
                '\n' => out.push_str("\\n"),
                '\r' => out.push_str("\\r"),
                '\t' => out.push_str("\\t"),
                c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
                c => out.push(c),
            }
        }
        out.push('"');
    }
    out.push_str("]]");
    out
}

impl Body {
    /// Load a USD layer (.usda text): rigid bodies are links, their Cube / Cylinder / Capsule / Sphere collision prims the shapes, and the physics joints between them the tree (joints go by their prim's last element).
    pub fn from_usd(usda: &str, options: &Options) -> Result<Body, Error> {
        Self::from_model(usd::parse(usda)?, options)
    }

    fn from_model(model: usd::Model, options: &Options) -> Result<Body, Error> {
        if !(options.padding_m.is_finite() && options.padding_m >= 0.0) {
            return Err(Error::Padding(options.padding_m));
        }
        let index: HashMap<&str, usize> = model
            .links
            .iter()
            .enumerate()
            .map(|(i, l)| (l.as_str(), i))
            .collect();
        if index.len() != model.links.len() {
            return Err(Error::Usd("a rigid body is listed twice".into()));
        }
        let link_index = |path: &str| {
            index
                .get(path)
                .copied()
                .ok_or_else(|| Error::UnknownLink(path.to_string()))
        };
        // selected links, by full path or last element
        let selected: Option<HashSet<usize>> = match &options.links {
            None => None,
            Some(wanted) => {
                let mut chosen = HashSet::new();
                for name in wanted {
                    let matches: Vec<usize> = (0..model.links.len())
                        .filter(|&i| {
                            model
                                .links
                                .get(i)
                                .is_some_and(|l| l == name || usd::short_name(l) == name)
                        })
                        .collect();
                    if matches.is_empty() {
                        return Err(Error::UnknownLink(name.clone()));
                    }
                    chosen.extend(matches);
                }
                Some(chosen)
            }
        };
        // shapes per link
        let mut shapes_of: Vec<Vec<(Transform, Shape)>> = vec![Vec::new(); model.links.len()];
        for collision in &model.collisions {
            let link = link_index(&collision.link)?;
            if selected.as_ref().is_some_and(|s| !s.contains(&link)) {
                continue;
            }
            let shape = collision
                .shape
                .clone()
                .map_err(|geometry| Error::UnsupportedGeometry {
                    link: collision.link.clone(),
                    geometry,
                })?;
            if let Some(shapes) = shapes_of.get_mut(link) {
                shapes.push((collision.origin, shape));
            }
        }
        // the tree: each link's parent joint, and the roots no joint has as its child
        let mut joints: Vec<Joint> = Vec::with_capacity(model.joints.len());
        let mut parent_joint: HashMap<usize, usize> = HashMap::new();
        for joint in &model.joints {
            let (parent, child) = (link_index(&joint.parent)?, link_index(&joint.child)?);
            if parent_joint.insert(child, joints.len()).is_some() {
                return Err(Error::Usd(format!(
                    "link {:?} is the child of two joints",
                    joint.child
                )));
            }
            joints.push(Joint {
                name: joint.name.clone(),
                kind: joint.kind,
                parent,
                child,
                origin: joint.origin,
                child_offset: joint.child_offset,
                axis: joint.axis,
                needed: false,
            });
        }
        // each shape-owning link's root, walking up parent joints (a walk longer than the joint count is a loop)
        let root_of = |mut link: usize| -> Result<usize, Error> {
            for _ in 0..=joints.len() {
                match parent_joint.get(&link).and_then(|&j| joints.get(j)) {
                    Some(joint) => link = joint.parent,
                    None => return Ok(link),
                }
            }
            Err(Error::Usd("the joints form a loop".into()))
        };
        let owners: Vec<usize> = (0..model.links.len())
            .filter(|&l| shapes_of.get(l).is_some_and(|s| !s.is_empty()))
            .collect();
        let mut root = None;
        for &link in &owners {
            let link_root = root_of(link)?;
            if root.is_some_and(|r| r != link_root) {
                return Err(Error::Usd(
                    "the selected shapes hang from more than one root body".into(),
                ));
            }
            root = Some(link_root);
        }
        let root = match root {
            Some(root) => root,
            None => (0..model.links.len())
                .find(|l| !parent_joint.contains_key(l))
                .unwrap_or(0),
        };
        // the root's tree breadth-first, so every joint comes after the one that places its parent
        let mut ordered: Vec<Joint> = Vec::with_capacity(joints.len());
        let mut frontier = std::collections::VecDeque::from([root]);
        while let Some(link) = frontier.pop_front() {
            for joint in joints.iter().filter(|j| j.parent == link) {
                frontier.push_back(joint.child);
                ordered.push(joint.clone());
            }
            if ordered.len() > joints.len() {
                return Err(Error::Usd("the joints form a loop".into()));
            }
        }
        // a joint is needed when selected geometry hangs below it
        let ordered_parent: HashMap<usize, usize> = ordered
            .iter()
            .enumerate()
            .map(|(i, j)| (j.child, i))
            .collect();
        let mut needed_links = owners.clone();
        while let Some(link) = needed_links.pop() {
            let Some(joint) = ordered_parent.get(&link).and_then(|&j| ordered.get_mut(j)) else {
                continue;
            };
            if !joint.needed {
                joint.needed = true;
                needed_links.push(joint.parent);
            }
        }
        if let Some(joint) = ordered
            .iter()
            .find(|j| j.needed && j.kind == JointKind::Unsupported)
        {
            let kind = model
                .joints
                .iter()
                .find(|u| u.name == joint.name)
                .map_or("unsupported", |u| &u.type_name);
            return Err(Error::UnsupportedJoint {
                joint: joint.name.clone(),
                kind: kind.to_string(),
            });
        }
        let labeled: Vec<LabeledLink> = owners
            .iter()
            .map(|&link| LabeledLink {
                link,
                shapes: shapes_of.get(link).cloned().unwrap_or_default(),
            })
            .collect();
        let names: Vec<String> = owners
            .iter()
            .filter_map(|&l| model.links.get(l).cloned())
            .collect();
        let label_field = label_field_name(&names);
        Ok(Body {
            links: model.links,
            root,
            joints: ordered,
            labeled,
            names: names.into(),
            label_field: label_field.into(),
            padding_m: options.padding_m,
        })
    }

    /// The root body's name (its prim's last element): the frame `pose` takes the cloud's frame in.
    pub fn root_link(&self) -> &str {
        self.links
            .get(self.root)
            .map_or("", |path| usd::short_name(path))
    }

    /// The root body's full prim path.
    pub fn root_link_path(&self) -> &str {
        self.links.get(self.root).map_or("", String::as_str)
    }

    /// The label names: prim paths of the links that own selected shapes, in USD traversal order. Label k (1-based) is `label_names()[k - 1]`; 0 is no hit.
    pub fn label_names(&self) -> &[String] {
        &self.names
    }

    /// The appended label field's name in [`Mode::Label`]: `["enum",["<name1>",...]]`.
    pub fn label_field_name(&self) -> &str {
        &self.label_field
    }

    /// The joints whose positions `pose` needs.
    pub fn needed_joints(&self) -> impl Iterator<Item = &str> {
        self.joints
            .iter()
            .filter(|j| j.needed && j.kind != JointKind::Fixed)
            .map(|j| j.name.as_str())
    }

    /// How many collision shapes are masked against.
    pub fn shape_count(&self) -> usize {
        self.labeled.iter().map(|l| l.shapes.len()).sum()
    }

    /// The padding (m) this body was loaded with.
    pub fn padding_m(&self) -> f64 {
        self.padding_m
    }

    /// Each rigid body's pose in the root body at the joint positions `position_of` gives (by prim path).
    pub fn link_poses(
        &self,
        position_of: impl Fn(&str) -> Option<f64>,
    ) -> Result<Vec<(&str, Transform)>, Error> {
        let poses = self.root_from_links(&position_of)?;
        Ok(self.links.iter().map(String::as_str).zip(poses).collect())
    }

    fn root_from_links(
        &self,
        position_of: &dyn Fn(&str) -> Option<f64>,
    ) -> Result<Vec<Transform>, Error> {
        let mut root_from_link = vec![Transform::IDENTITY; self.links.len()];
        for joint in &self.joints {
            let motion = match joint.kind {
                JointKind::Fixed | JointKind::Unsupported => Transform::IDENTITY,
                kind => {
                    let q = match position_of(&joint.name).filter(|q| q.is_finite()) {
                        Some(q) => q,
                        None if joint.needed => {
                            return Err(Error::MissingJoint(joint.name.clone()))
                        }
                        None => 0.0,
                    };
                    if kind == JointKind::Revolute {
                        Transform::from_axis_angle(joint.axis, q)
                    } else {
                        Transform::from_translation(joint.axis.map(|a| a * q))
                    }
                }
            };
            let root_from_parent = root_from_link
                .get(joint.parent)
                .copied()
                .unwrap_or(Transform::IDENTITY);
            if let Some(child) = root_from_link.get_mut(joint.child) {
                *child = root_from_parent
                    .then(&joint.origin)
                    .then(&motion)
                    .then(&joint.child_offset);
            }
        }
        Ok(root_from_link)
    }

    /// The body at the joint positions `position_of` gives (by joint name), in a cloud frame whose pose in the root body is `root_from_cloud`. Joints that move no selected geometry may be missing.
    pub fn pose(
        &self,
        position_of: impl Fn(&str) -> Option<f64>,
        root_from_cloud: &Transform,
    ) -> Result<PosedBody, Error> {
        let root_from_link = self.root_from_links(&position_of)?;
        let cloud_from_root = root_from_cloud.inverse();
        let padding = self.padding_m;
        let mut links = Vec::with_capacity(self.labeled.len());
        let mut shapes = Vec::with_capacity(self.shape_count());
        let mut body_box = Aabb::EMPTY;
        for labeled in &self.labeled {
            let cloud_from_link = cloud_from_root.then(
                root_from_link
                    .get(labeled.link)
                    .unwrap_or(&Transform::IDENTITY),
            );
            let start = shapes.len();
            let mut link_box = Aabb::EMPTY;
            for (link_from_shape, shape) in &labeled.shapes {
                let cloud_from_shape = cloud_from_link.then(link_from_shape);
                // the shape's box in the cloud frame, grown by the padding
                let half = shape.half_extents();
                let r = &cloud_from_shape.rotation;
                let reach = r.map(|row| {
                    row[0].abs() * half[0]
                        + row[1].abs() * half[1]
                        + row[2].abs() * half[2]
                        + padding
                });
                let centre = cloud_from_shape.translation;
                let shape_box = Aabb {
                    low: zip3(centre, reach, |c, r| c - r),
                    high: zip3(centre, reach, |c, r| c + r),
                };
                link_box = link_box.union(&shape_box);
                shapes.push(PosedShape {
                    bounds: shape_box,
                    shape_from_cloud: cloud_from_shape.inverse(),
                    test: shape.padded(padding),
                });
            }
            body_box = body_box.union(&link_box);
            links.push(PosedLink {
                bounds: link_box,
                start,
                end: shapes.len(),
            });
        }
        Ok(PosedBody {
            bounds: body_box,
            links,
            shapes,
            names: self.names.clone(),
            label_field: self.label_field.clone(),
        })
    }
}

/// `[f(a0, b0), f(a1, b1), f(a2, b2)]`.
fn zip3(a: [f64; 3], b: [f64; 3], f: impl Fn(f64, f64) -> f64) -> [f64; 3] {
    [f(a[0], b[0]), f(a[1], b[1]), f(a[2], b[2])]
}

/// An axis-aligned box in the cloud frame.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Aabb {
    low: [f64; 3],
    high: [f64; 3],
}

impl Aabb {
    const EMPTY: Aabb = Aabb {
        low: [f64::INFINITY; 3],
        high: [f64::NEG_INFINITY; 3],
    };

    fn union(&self, other: &Aabb) -> Aabb {
        Aabb {
            low: zip3(self.low, other.low, f64::min),
            high: zip3(self.high, other.high, f64::max),
        }
    }

    /// False for NaN coordinates.
    #[inline(always)]
    fn holds(&self, p: &[f64; 3]) -> bool {
        p[0] >= self.low[0]
            && p[0] <= self.high[0]
            && p[1] >= self.low[1]
            && p[1] <= self.high[1]
            && p[2] >= self.low[2]
            && p[2] <= self.high[2]
    }
}

#[derive(Debug, Clone)]
struct PosedShape {
    bounds: Aabb,
    shape_from_cloud: Transform,
    test: PaddedShape,
}

#[derive(Debug, Clone)]
struct PosedLink {
    bounds: Aabb,
    start: usize,
    end: usize,
}

/// The body at one joint state, in a cloud's frame.
#[derive(Debug, Clone)]
pub struct PosedBody {
    bounds: Aabb,
    links: Vec<PosedLink>,
    shapes: Vec<PosedShape>,
    names: Arc<[String]>,
    label_field: Arc<str>,
}

impl PosedBody {
    /// The label of `p` (cloud frame, metres): k when it is on `label_names()[k - 1]` (the first such link), 0 off the body. NaN is off the body.
    #[inline]
    pub fn label(&self, p: [f64; 3]) -> u32 {
        if !self.bounds.holds(&p) {
            return 0;
        }
        for (k, link) in self.links.iter().enumerate() {
            if !link.bounds.holds(&p) {
                continue;
            }
            let shapes = self.shapes.get(link.start..link.end).unwrap_or(&[]);
            if shapes
                .iter()
                .any(|s| s.bounds.holds(&p) && s.test.within(s.shape_from_cloud.apply(p)))
            {
                return k as u32 + 1;
            }
        }
        0
    }

    /// Whether `p` (cloud frame, metres) is on the body: inside a shape or within the padding of one.
    #[inline]
    pub fn contains(&self, p: [f64; 3]) -> bool {
        self.label(p) != 0
    }

    /// The label names, as [`Body::label_names`].
    pub fn label_names(&self) -> &[String] {
        &self.names
    }

    /// The appended label field's name, as [`Body::label_field_name`].
    pub fn label_field_name(&self) -> &str {
        &self.label_field
    }

    /// One flag per point, true where the point is on the body.
    pub fn mask<P>(&self, points: &[P], xyz: impl Fn(&P) -> [f64; 3]) -> Vec<bool> {
        points.iter().map(|p| self.contains(xyz(p))).collect()
    }

    /// One label per point (see [`PosedBody::label`]).
    pub fn labels<P>(&self, points: &[P], xyz: impl Fn(&P) -> [f64; 3]) -> Vec<u32> {
        points.iter().map(|p| self.label(xyz(p))).collect()
    }

    /// Drop the points on the body, keeping the others in order; returns how many were dropped.
    pub fn retain<P>(&self, points: &mut Vec<P>, xyz: impl Fn(&P) -> [f64; 3]) -> usize {
        let before = points.len();
        points.retain(|p| !self.contains(xyz(p)));
        before - points.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_box_body_filters_and_labels_a_cloud() {
        let usda = r#"#usda 1.0
def Xform "robot" ( apiSchemas = ["PhysicsRigidBodyAPI"] ) {
    def Cube "box" ( prepend apiSchemas = ["PhysicsCollisionAPI"] ) { double size = 1 }
}"#;
        let body = Body::from_usd(
            usda,
            &Options {
                padding_m: 0.05,
                links: None,
            },
        )
        .unwrap();
        assert_eq!(body.label_names(), ["/robot"]);
        let posed = body.pose(|_joint| None, &Transform::IDENTITY).unwrap();
        let cloud = PointCloud::from_xyz(&[[0.0, 0.0, 0.0], [5.0, 0.0, 0.0]]);
        assert_eq!(mask_cloud(&posed, &cloud, Mode::Filter).unwrap().width, 1);
        let labeled = mask_cloud(&posed, &cloud, Mode::Label).unwrap();
        assert_eq!(labeled.fields[3].name, r#"["enum",["/robot"]]"#);
    }

    #[test]
    fn enum_field_names_escape_like_json() {
        let names = ["/a\"b".to_string(), "/c\\d\n\u{1}".to_string()];
        assert_eq!(
            super::label_field_name(&names),
            r#"["enum",["/a\"b","/c\\d\n\u0001"]]"#
        );
        assert_eq!(super::label_field_name(&[]), r#"["enum",[]]"#);
    }
}

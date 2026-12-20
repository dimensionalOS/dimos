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

//! The compiled world posed from the world's observations: each robot's root and each object from its body state, each joint from its joint state, then MuJoCo's forward kinematics; and what a sensor at a frame of it sees past.

use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;

use dimos_sim2::{Entity, WorldMirror, WORLD};

use crate::math::{
    add, axis_angle2quat, conjugate, mat2quat, mul_mat_vec, mul_quat, normalize4, quat2mat,
    rot_vec_quat, scale, sub, Mat3, Quat, Vec3,
};
use crate::names::resolved;
use crate::shapes::{JointKind, Shapes};

/// The key a world marks each robot's entity with (sim.py's ROBOT).
pub const ROBOT: &str = "robot";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Frame {
    Body(usize),
    Site(usize),
}

/// A view's own poses of the shared compiled world.
#[derive(Clone)]
pub struct View {
    pub shapes: Arc<Shapes>,
    qpos: Vec<f64>,
    mocap_pos: Vec<Vec3>,
    mocap_quat: Vec<Quat>,
    pub time: f64,
    pub xpos: Vec<Vec3>,
    pub xquat: Vec<Quat>,
    pub xmat: Vec<Mat3>,
    robots: BTreeSet<String>,
    roots: HashMap<String, Option<usize>>,
    joints: HashMap<String, Option<usize>>,
    objects: HashMap<String, Option<usize>>,
    frames: HashMap<String, Frame>,
    /// A body's pose in the jointed (or mocap) body above it that moves it, at the reference configuration.
    offsets: HashMap<usize, (Vec3, Quat)>,
}

impl View {
    pub fn new(shapes: Arc<Shapes>) -> View {
        let mocaps = shapes.body_mocap.iter().filter(|&&m| m >= 0).count();
        let mut mocap_pos = vec![[0.0; 3]; mocaps];
        let mut mocap_quat = vec![[1.0, 0.0, 0.0, 0.0]; mocaps];
        // MjData starts a mocap body where its model put it.
        for (body, &mocap) in shapes.body_mocap.iter().enumerate() {
            if let Ok(mocap) = usize::try_from(mocap) {
                mocap_pos[mocap] = shapes.body_pos[body];
                mocap_quat[mocap] = shapes.body_quat[body];
            }
        }
        let nbody = shapes.nbody();
        let mut view = View {
            qpos: shapes.qpos0.clone(),
            mocap_pos,
            mocap_quat,
            time: 0.0,
            xpos: vec![[0.0; 3]; nbody],
            xquat: vec![[1.0, 0.0, 0.0, 0.0]; nbody],
            xmat: vec![[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]; nbody],
            robots: BTreeSet::new(),
            roots: HashMap::new(),
            joints: HashMap::new(),
            objects: HashMap::new(),
            frames: HashMap::new(),
            offsets: HashMap::new(),
            shapes,
        };
        view.kinematics();
        view
    }

    /// Pose the world as `world` last said it is.
    pub fn update(&mut self, world: &WorldMirror) {
        let mut entities: Vec<(i64, &Entity)> =
            world.entities().filter(|(id, _)| *id != WORLD).collect();
        entities.sort_by_key(|(id, _)| *id);
        self.robots = entities
            .iter()
            .filter(|(_, entity)| entity.cbor.contains_key(ROBOT))
            .filter_map(|(_, entity)| entity.path.clone())
            .collect();
        for (_, entity) in entities {
            let Some(path) = entity.path.as_deref() else {
                continue;
            };
            if self.robots.contains(path) {
                if let Some(root) = self.root(path) {
                    self.pose_entity(entity, root);
                }
            } else if path.contains('/') {
                let Some([position, _, _]) = entity.joint else {
                    continue;
                };
                // A robot's joint keeps its robot's id (a namespace, which may itself hold "/"); another's drops its owner.
                let name = if self.robot_of(path).is_some() {
                    path
                } else {
                    path.split_once('/').map_or(path, |(_, rest)| rest)
                };
                if let Some(joint) = self.joint(name) {
                    self.qpos[self.shapes.jnt_qposadr[joint]] = position;
                }
            } else if let Some(body) = self.object_body(path) {
                self.pose_entity(entity, body);
            }
        }
        self.time = world.time();
        self.kinematics();
    }

    /// The robot whose namespace `name` is under, the deepest as one robot's namespace may hold another's.
    pub fn robot_of(&self, name: &str) -> Option<String> {
        self.robots
            .iter()
            .filter(|robot| name.starts_with(&format!("{robot}/")))
            .max_by_key(|robot| robot.len())
            .cloned()
    }

    /// A robot's root body: its one body whose parent is not its own, None when the world has none (or several: a view of part of the world).
    pub fn root(&mut self, robot: &str) -> Option<usize> {
        if let Some(root) = self.roots.get(robot) {
            return *root;
        }
        let prefix = format!("{robot}/");
        let names = &self.shapes.body_names;
        let under: Vec<usize> = (1..self.shapes.nbody())
            .filter(|&body| {
                names[body].starts_with(&prefix)
                    && !names[self.shapes.body_parent[body]].starts_with(&prefix)
            })
            .collect();
        let root = match under.as_slice() {
            [root] => Some(*root),
            [] => None,
            several => {
                tracing::error!(robot, roots = ?several.iter().map(|b| &names[*b]).collect::<Vec<_>>(), "a robot has several root bodies in this world");
                None
            }
        };
        self.roots.insert(robot.to_string(), root);
        root
    }

    fn joint(&mut self, name: &str) -> Option<usize> {
        if let Some(joint) = self.joints.get(name) {
            return *joint;
        }
        let names = &self.shapes.joint_names;
        let joint = resolved(names, name).and_then(|found| names.iter().position(|n| n == found));
        self.joints.insert(name.to_string(), joint);
        joint
    }

    fn object_body(&mut self, path: &str) -> Option<usize> {
        if let Some(body) = self.objects.get(path) {
            return *body;
        }
        let body = self.body_named(path);
        self.objects.insert(path.to_string(), body);
        body
    }

    fn body_named(&self, name: &str) -> Option<usize> {
        let names = &self.shapes.body_names;
        resolved(names, name).and_then(|found| names.iter().position(|n| n == found))
    }

    /// A body or site by (namespaced) name, a body first.
    pub fn frame(&mut self, name: &str) -> Result<Frame, String> {
        if let Some(frame) = self.frames.get(name) {
            return Ok(*frame);
        }
        let sites = &self.shapes.site_names;
        let frame = self
            .body_named(name)
            .map(Frame::Body)
            .or_else(|| {
                resolved(sites, name)
                    .and_then(|found| sites.iter().position(|n| n == found))
                    .map(Frame::Site)
            })
            .ok_or_else(|| format!("no body or site named {name:?}"))?;
        self.frames.insert(name.to_string(), frame);
        Ok(frame)
    }

    /// The robot a frame is part of, by its name.
    pub fn owner(&mut self, frame: &str) -> Result<Option<String>, String> {
        let name = match self.frame(frame)? {
            Frame::Body(body) => &self.shapes.body_names[body],
            Frame::Site(site) => &self.shapes.site_names[site],
        };
        Ok(self.robot_of(name))
    }

    /// The body a frame rides.
    pub fn body_of(&self, frame: Frame) -> usize {
        match frame {
            Frame::Body(body) => body,
            Frame::Site(site) => self.shapes.site_body[site],
        }
    }

    /// The body that moves a frame: its own, or the first above it with a joint (or a mocap body), else the one just under the world.
    pub fn moving_body(&self, frame: Frame) -> usize {
        let shapes = &self.shapes;
        let mut body = self.body_of(frame);
        while shapes.body_jntadr[body] < 0
            && shapes.body_mocap[body] < 0
            && shapes.body_parent[body] != 0
        {
            body = shapes.body_parent[body];
        }
        body
    }

    /// A frame's world position and its rotation (a site's quaternion from its matrix, mju_mat2Quat).
    pub fn pose(&self, frame: Frame) -> (Vec3, Quat) {
        match frame {
            Frame::Body(body) => (self.xpos[body], self.xquat[body]),
            Frame::Site(site) => {
                let (position, matrix) = self.site_pose(site);
                (position, mat2quat(&matrix))
            }
        }
    }

    fn site_pose(&self, site: usize) -> (Vec3, Mat3) {
        let shapes = &self.shapes;
        self.local_to_global(
            shapes.site_body[site],
            shapes.site_pos[site],
            shapes.site_quat[site],
        )
    }

    /// mj_local2Global: a pose in a body's frame in the world's.
    pub fn local_to_global(&self, body: usize, position: Vec3, quat: Quat) -> (Vec3, Mat3) {
        let position = add(mul_mat_vec(&self.xmat[body], position), self.xpos[body]);
        (position, quat2mat(mul_quat(self.xquat[body], quat)))
    }

    /// A geom's world position and rotation.
    pub fn geom_pose(&self, geom: usize) -> (Vec3, Mat3) {
        let shapes = &self.shapes;
        self.local_to_global(
            shapes.geom_body[geom],
            shapes.geom_pos[geom],
            shapes.geom_quat[geom],
        )
    }

    fn body_joints(&self, body: usize) -> std::ops::Range<usize> {
        match usize::try_from(self.shapes.body_jntadr[body]) {
            Ok(start) => start..start + self.shapes.body_jntnum[body],
            Err(_) => 0..0,
        }
    }

    /// mj_kinematics over the bodies (sites and geoms are posed when asked for).
    fn kinematics(&mut self) {
        let shapes = Arc::clone(&self.shapes);
        for body in 1..shapes.nbody() {
            let joints = self.body_joints(body);
            let (mut xpos, mut xquat);
            if joints.len() == 1 && shapes.jnt_kind[joints.start] == JointKind::Free {
                let q = shapes.jnt_qposadr[joints.start];
                xpos = [self.qpos[q], self.qpos[q + 1], self.qpos[q + 2]];
                xquat = normalize4([
                    self.qpos[q + 3],
                    self.qpos[q + 4],
                    self.qpos[q + 5],
                    self.qpos[q + 6],
                ]);
            } else {
                let parent = shapes.body_parent[body];
                let (body_pos, body_quat) = match usize::try_from(shapes.body_mocap[body]) {
                    Ok(mocap) => (self.mocap_pos[mocap], normalize4(self.mocap_quat[mocap])),
                    Err(_) => (shapes.body_pos[body], shapes.body_quat[body]),
                };
                if parent != 0 {
                    xpos = add(mul_mat_vec(&self.xmat[parent], body_pos), self.xpos[parent]);
                    xquat = mul_quat(self.xquat[parent], body_quat);
                } else {
                    xpos = body_pos;
                    xquat = body_quat;
                }
                for joint in joints {
                    let q = shapes.jnt_qposadr[joint];
                    let anchor = add(rot_vec_quat(shapes.jnt_pos[joint], xquat), xpos);
                    match shapes.jnt_kind[joint] {
                        JointKind::Slide => {
                            let axis = rot_vec_quat(shapes.jnt_axis[joint], xquat);
                            xpos = add(xpos, scale(axis, self.qpos[q] - shapes.qpos0[q]));
                        }
                        kind @ (JointKind::Ball | JointKind::Hinge) => {
                            let local = if kind == JointKind::Ball {
                                normalize4([
                                    self.qpos[q],
                                    self.qpos[q + 1],
                                    self.qpos[q + 2],
                                    self.qpos[q + 3],
                                ])
                            } else {
                                axis_angle2quat(
                                    shapes.jnt_axis[joint],
                                    self.qpos[q] - shapes.qpos0[q],
                                )
                            };
                            xquat = mul_quat(xquat, local);
                            xpos = sub(anchor, rot_vec_quat(shapes.jnt_pos[joint], xquat));
                        }
                        // MuJoCo allows a free joint only alone on its body.
                        JointKind::Free => {}
                    }
                }
            }
            xquat = normalize4(xquat);
            self.xpos[body] = xpos;
            self.xquat[body] = xquat;
            self.xmat[body] = quat2mat(xquat);
        }
    }

    fn pose_entity(&mut self, entity: &Entity, body: usize) {
        let Some(motion) = &entity.motion else {
            return;
        };
        let t = motion.pose.translation.vector;
        let r = motion.pose.rotation.quaternion();
        let (body, position, quat) = self.moved_by(body, [t.x, t.y, t.z], [r.w, r.i, r.j, r.k]);
        let shapes = Arc::clone(&self.shapes);
        if let Ok(mocap) = usize::try_from(shapes.body_mocap[body]) {
            self.mocap_pos[mocap] = position;
            self.mocap_quat[mocap] = quat;
            return;
        }
        let Ok(joint) = usize::try_from(shapes.body_jntadr[body]) else {
            return;
        };
        if shapes.jnt_kind[joint] != JointKind::Free {
            return;
        }
        let q = shapes.jnt_qposadr[joint];
        self.qpos[q..q + 3].copy_from_slice(&position);
        self.qpos[q + 3..q + 7].copy_from_slice(&quat);
    }

    /// The body that moves `body` (itself, or the jointed or mocap body above it) and its pose for `body` to be at position, quat.
    fn moved_by(&mut self, body: usize, position: Vec3, quat: Quat) -> (usize, Vec3, Quat) {
        let shapes = Arc::clone(&self.shapes);
        let mut holder = body;
        while shapes.body_jntadr[holder] < 0 && shapes.body_mocap[holder] < 0 {
            let parent = shapes.body_parent[holder];
            if parent == 0 {
                return (body, position, quat);
            }
            holder = parent;
        }
        if holder == body {
            return (body, position, quat);
        }
        let (offset_position, offset_quat) = *self.offsets.entry(body).or_insert_with(|| {
            let reference = View::new(Arc::clone(&shapes));
            let to_holder = conjugate(reference.xquat[holder]);
            (
                rot_vec_quat(sub(reference.xpos[body], reference.xpos[holder]), to_holder),
                mul_quat(to_holder, reference.xquat[body]),
            )
        });
        let rotation = mul_quat(quat, conjugate(offset_quat));
        (
            holder,
            sub(position, rot_vec_quat(offset_position, rotation)),
            rotation,
        )
    }

    /// The bodies a sensor at `mounted_at` sees past: the body it is mounted in and what that body carries, and every body of `blind_to_robots`. A sensor fixed to the world (fused into its body) has no body of its own to see past: the world and what is fixed to it (the roots other things move under) stay in sight.
    pub fn blind(
        &mut self,
        mounted_at: Option<&str>,
        blind_to_robots: &[String],
    ) -> Result<BTreeSet<usize>, String> {
        let mut blind = BTreeSet::new();
        if let Some(frame) = mounted_at {
            let frame = self.frame(frame)?;
            if self.body_of(frame) != 0 {
                blind.insert(self.mount(frame));
                blind.extend(self.carried_by(frame));
            }
        }
        for robot in blind_to_robots {
            if let Some(root) = self.root(robot) {
                blind.extend(self.under(root));
            }
        }
        Ok(blind)
    }

    /// A body and every body below it, jointed or not.
    pub fn under(&self, root: usize) -> BTreeSet<usize> {
        let mut under = BTreeSet::from([root]);
        for body in root + 1..self.shapes.nbody() {
            if under.contains(&self.shapes.body_parent[body]) {
                under.insert(body);
            }
        }
        under
    }

    /// The bodies fixed (no joint between) under a frame's body.
    fn carried_by(&self, frame: Frame) -> Vec<usize> {
        let shapes = &self.shapes;
        let index = self.body_of(frame);
        (index + 1..shapes.nbody())
            .filter(|&body| {
                let mut holder = body;
                while holder > index && shapes.body_jntnum[holder] == 0 {
                    holder = shapes.body_parent[holder];
                }
                holder == index
            })
            .collect()
    }

    /// The first body from a frame's up that has geoms (or the one just under the world).
    fn mount(&self, frame: Frame) -> usize {
        let shapes = &self.shapes;
        let mut body = self.body_of(frame);
        while shapes.body_geomnum[body] == 0 {
            let parent = shapes.body_parent[body];
            if parent == 0 {
                return body;
            }
            body = parent;
        }
        body
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A world with a camera site fixed to it, a fixed `traffic/anchor` with a sliding `traffic/agent` under it, and
    /// a free `robot/base` carrying a fixed `robot/camera` with its own site.
    fn world() -> View {
        let n = 5;
        let shapes = Shapes {
            body_names: [
                "world",
                "traffic/anchor",
                "traffic/agent",
                "robot/base",
                "robot/camera",
            ]
            .map(String::from)
            .to_vec(),
            joint_names: vec!["traffic/agent_x".into(), "robot/free".into()],
            site_names: vec!["watch/camera_optical".into(), "robot/camera_optical".into()],
            gravity: [0.0, 0.0, -9.81],
            qpos0: vec![0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            body_parent: vec![0, 0, 1, 0, 3],
            body_pos: vec![[0.0; 3]; n],
            body_quat: vec![[1.0, 0.0, 0.0, 0.0]; n],
            body_mocap: vec![-1; n],
            body_jntadr: vec![-1, -1, 0, 1, -1],
            body_jntnum: vec![0, 0, 1, 1, 0],
            body_weld: vec![0, 0, 2, 3, 3],
            body_geomnum: vec![1, 0, 1, 1, 1],
            jnt_kind: vec![JointKind::Slide, JointKind::Free],
            jnt_qposadr: vec![0, 1],
            jnt_pos: vec![[0.0; 3]; 2],
            jnt_axis: vec![[1.0, 0.0, 0.0]; 2],
            site_body: vec![0, 4],
            site_pos: vec![[0.0; 3]; 2],
            site_quat: vec![[1.0, 0.0, 0.0, 0.0]; 2],
            geom_body: vec![],
            geom_type: vec![],
            geom_group: vec![],
            geom_alpha: vec![],
            geom_size: vec![],
            geom_rbound: vec![],
            geom_pos: vec![],
            geom_quat: vec![],
            geom_mesh: vec![],
            mesh_vertadr: vec![],
            mesh_vertnum: vec![],
            mesh_faceadr: vec![],
            mesh_facenum: vec![],
            mesh_vert: vec![],
            mesh_face: vec![],
        };
        View::new(Arc::new(shapes))
    }

    #[test]
    fn a_sensor_fixed_to_the_world_sees_everything_moving_under_its_fixed_roots() {
        // the traffic watch camera, welded to a static spawn point, is fused into the world: it used to be blind to
        // the world and to traffic/anchor, so to every traffic agent
        let mut view = world();
        let blind = view.blind(Some("watch/camera_optical"), &[]).unwrap();
        assert!(blind.is_empty(), "{blind:?}");
    }

    #[test]
    fn a_sensor_on_a_robot_sees_past_its_own_housing_and_its_robot() {
        let mut view = world();
        assert_eq!(
            view.blind(Some("robot/camera_optical"), &[]).unwrap(),
            BTreeSet::from([4])
        );
        let robot = vec!["robot".to_string()];
        assert_eq!(
            view.blind(Some("robot/camera_optical"), &robot).unwrap(),
            BTreeSet::from([3, 4])
        );
    }
}

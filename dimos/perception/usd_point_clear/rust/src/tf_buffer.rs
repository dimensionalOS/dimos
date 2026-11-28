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

//! The tf tree by the stamps of its samples, interpolated at a stamp.
//!
//! Each frame has one parent edge. An edge from `tf_static`, or one whose samples have never
//! changed, holds at every stamp; any other edge answers only between two of its samples
//! (lerp + slerp), so a stamp past its newest sample waits for the next one.

use std::collections::{HashMap, VecDeque};

use nalgebra::Isometry3;

pub type FrameId = usize;

/// A frame's place under the cloud's chain: the chain index it reaches, and its pose in that frame.
type InChain = (usize, Isometry3<f64>);

/// An edge at a stamp.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum At {
    Pose(Isometry3<f64>),
    /// The stamp is past the newest sample: a later one may still come.
    Later,
    /// The stamp is before every sample kept: it never will.
    Never,
}

struct Edge {
    parent: FrameId,
    samples: VecDeque<(f64, Isometry3<f64>)>,
    from_static: bool,
    /// Some sample differed from the first.
    moved: bool,
    first: Option<(f64, Isometry3<f64>)>,
    /// Distinct stamps seen.
    count: u64,
    newest: f64,
}

impl Edge {
    fn holds(&self) -> bool {
        self.from_static || (!self.moved && self.count >= 2)
    }

    fn at(&self, stamp: f64) -> At {
        if self.holds() {
            return At::Pose(
                self.samples
                    .back()
                    .map_or_else(Isometry3::identity, |s| s.1),
            );
        }
        let after = self.samples.partition_point(|s| s.0 < stamp);
        match (
            after.checked_sub(1).map(|i| self.samples[i]),
            self.samples.get(after),
        ) {
            (_, Some(&(ts, pose))) if ts == stamp => At::Pose(pose),
            (Some((t0, p0)), Some(&(t1, p1))) => {
                At::Pose(p0.lerp_slerp(&p1, (stamp - t0) / (t1 - t0)))
            }
            (_, None) => At::Later,
            (None, Some(_)) => At::Never,
        }
    }

    /// The mean time between samples, once there are two.
    fn period(&self) -> Option<f64> {
        let (first, _) = self.first?;
        (self.count >= 2).then(|| (self.newest - first) / (self.count - 1) as f64)
    }
}

#[derive(Default)]
pub struct TfBuffer {
    ids: HashMap<String, FrameId>,
    names: Vec<String>,
    /// Per frame, the edge to its parent.
    edges: Vec<Option<Edge>>,
    /// Bumped when a frame appears or changes parent.
    pub topology: u64,
    /// Samples before this stamp are dropped, keeping the one just before it.
    keep_from: f64,
    // Per lookup: each frame's pose in the cloud's chain ancestor it first reaches, by lookup number.
    memo: Vec<(u64, Option<InChain>)>,
    chain: Vec<(FrameId, Result<Isometry3<f64>, At>)>,
    chain_index: Vec<(u64, usize)>,
    lookups: u64,
}

impl TfBuffer {
    pub fn id(&mut self, frame: &str) -> FrameId {
        let frame = frame.trim_start_matches('/');
        if let Some(&id) = self.ids.get(frame) {
            return id;
        }
        let id = self.names.len();
        self.ids.insert(frame.to_string(), id);
        self.names.push(frame.to_string());
        self.edges.push(None);
        self.memo.push((0, None));
        self.chain_index.push((0, 0));
        self.topology += 1;
        id
    }

    pub fn find(&self, frame: &str) -> Option<FrameId> {
        self.ids.get(frame.trim_start_matches('/')).copied()
    }

    pub fn names(&self) -> &[String] {
        &self.names
    }

    /// Whether a frame has a parent or a child, i.e. tf has said anything about it.
    pub fn known(&self, frame: FrameId) -> bool {
        self.edges[frame].is_some() || self.edges.iter().flatten().any(|e| e.parent == frame)
    }

    pub fn insert(
        &mut self,
        parent: &str,
        child: &str,
        stamp: f64,
        pose: Isometry3<f64>,
        from_static: bool,
    ) {
        let (parent, child) = (self.id(parent), self.id(child));
        if parent == child {
            return;
        }
        let reparented = self.edges[child]
            .as_ref()
            .is_some_and(|e| e.parent != parent);
        if reparented || self.edges[child].is_none() {
            self.edges[child] = Some(Edge {
                parent,
                samples: VecDeque::new(),
                from_static,
                moved: false,
                first: None,
                count: 0,
                newest: f64::NEG_INFINITY,
            });
            self.topology += 1;
        }
        let keep_from = self.keep_from;
        let edge = self.edges[child].as_mut().unwrap();
        edge.from_static |= from_static;
        match edge.first {
            None => edge.first = Some((stamp, pose)),
            Some((_, first)) => edge.moved |= first != pose,
        }
        edge.newest = edge.newest.max(stamp);
        let at = edge.samples.partition_point(|s| s.0 < stamp);
        match edge.samples.get(at) {
            Some(s) if s.0 == stamp => edge.samples[at] = (stamp, pose),
            _ => {
                edge.samples.insert(at, (stamp, pose));
                edge.count += 1;
            }
        }
        prune(&mut edge.samples, keep_from);
    }

    /// Drop the samples no cloud stamped `stamp` or later needs.
    pub fn keep_from(&mut self, stamp: f64) {
        self.keep_from = self.keep_from.max(stamp);
        let keep_from = self.keep_from;
        for edge in self.edges.iter_mut().flatten() {
            prune(&mut edge.samples, keep_from);
        }
    }

    /// The slowest mean sample period of the edges between `from` and each target, over those still moving.
    pub fn slowest_period(&self, from: FrameId, targets: &[FrameId]) -> Option<f64> {
        let mut slowest: Option<f64> = None;
        let mut visit = |mut frame: FrameId| {
            while let Some(edge) = &self.edges[frame] {
                if !edge.holds() {
                    if let Some(period) = edge.period() {
                        slowest = Some(slowest.map_or(period, |s: f64| s.max(period)));
                    }
                }
                frame = edge.parent;
            }
        };
        visit(from);
        targets.iter().for_each(|&t| visit(t));
        slowest
    }

    /// Each target's pose in `cloud`'s frame at `stamp`, into `out` (None where tf does not connect them).
    /// Err is the worst edge state met on the way: Later before Never.
    pub fn poses(
        &mut self,
        cloud: FrameId,
        targets: &[FrameId],
        stamp: f64,
        out: &mut Vec<Option<Isometry3<f64>>>,
    ) -> Result<(), At> {
        self.lookups += 1;
        let lookup = self.lookups;
        let mut worst: Option<At> = None;
        let mut note = |state: At| {
            if worst != Some(At::Later) {
                worst = Some(state);
            }
        };
        // The cloud frame's chain to its root, each frame with its pose (chain frame -> cloud) or why it has none.
        self.chain.clear();
        let mut frame = cloud;
        let mut chain_from_cloud = Ok(Isometry3::identity());
        loop {
            self.chain_index[frame] = (lookup, self.chain.len());
            self.chain.push((frame, chain_from_cloud));
            let Some(edge) = &self.edges[frame] else {
                break;
            };
            chain_from_cloud = match (chain_from_cloud, edge.at(stamp)) {
                (Ok(below), At::Pose(pose)) => Ok(pose * below),
                (Err(state), _) | (Ok(_), state) => Err(state),
            };
            frame = edge.parent;
            if self.chain_index[frame].0 == lookup {
                break;
            }
        }
        out.clear();
        for &target in targets {
            let found = self.in_chain(target, stamp, lookup, &mut note);
            out.push(
                found.and_then(|(index, ancestor_from_target)| match self.chain[index].1 {
                    Ok(ancestor_from_cloud) => {
                        Some(ancestor_from_cloud.inverse() * ancestor_from_target)
                    }
                    Err(state) => {
                        note(state);
                        None
                    }
                }),
            );
        }
        match worst {
            Some(state) => Err(state),
            None => Ok(()),
        }
    }

    /// The first frame of the cloud's chain above `frame`, and `frame`'s pose in it.
    fn in_chain(
        &mut self,
        frame: FrameId,
        stamp: f64,
        lookup: u64,
        note: &mut impl FnMut(At),
    ) -> Option<InChain> {
        if self.chain_index[frame].0 == lookup {
            return Some((self.chain_index[frame].1, Isometry3::identity()));
        }
        if self.memo[frame].0 == lookup {
            return self.memo[frame].1;
        }
        let found = match &self.edges[frame] {
            None => None,
            Some(edge) => match edge.at(stamp) {
                At::Pose(parent_from_frame) => {
                    let parent = edge.parent;
                    self.in_chain(parent, stamp, lookup, note).map(
                        |(index, ancestor_from_parent)| {
                            (index, ancestor_from_parent * parent_from_frame)
                        },
                    )
                }
                state => {
                    note(state);
                    None
                }
            },
        };
        self.memo[frame] = (lookup, found);
        found
    }
}

fn prune(samples: &mut VecDeque<(f64, Isometry3<f64>)>, keep_from: f64) {
    let before = samples.partition_point(|s| s.0 < keep_from);
    for _ in 0..before.saturating_sub(1) {
        samples.pop_front();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Translation3, UnitQuaternion, Vector3};

    fn at_x(x: f64) -> Isometry3<f64> {
        Isometry3::from_parts(Translation3::new(x, 0.0, 0.0), UnitQuaternion::identity())
    }

    #[test]
    fn interpolates_by_stamp_waits_past_the_newest_and_holds_what_never_moves() {
        let mut tf = TfBuffer::default();
        // odom -> base moves 1 m per second; base -> lidar never moves; base -> arm comes on tf_static.
        tf.insert("odom", "base", 10.0, at_x(0.0), false);
        tf.insert("odom", "base", 11.0, at_x(1.0), false);
        tf.insert("base", "lidar", 10.0, at_x(0.5), false);
        tf.insert("base", "lidar", 11.0, at_x(0.5), false);
        tf.insert("base", "arm", 3.0, at_x(-0.25), true);
        let [lidar, odom, arm] = ["lidar", "odom", "arm"].map(|f| tf.find(f).unwrap());
        let mut out = Vec::new();
        tf.poses(lidar, &[odom, arm], 10.25, &mut out).unwrap();
        // odom in the lidar frame: -(0.25 + 0.5); the arm: -0.75 m behind the lidar.
        assert!((out[0].unwrap().translation.vector - Vector3::new(-0.75, 0.0, 0.0)).norm() < 1e-9);
        assert!((out[1].unwrap().translation.vector - Vector3::new(-0.75, 0.0, 0.0)).norm() < 1e-9);
        // Only what needs odom waits for a sample past 11.
        assert_eq!(tf.poses(lidar, &[odom], 11.5, &mut out), Err(At::Later));
        tf.poses(lidar, &[arm], 11.5, &mut out).unwrap();
        tf.insert("odom", "base", 12.0, at_x(2.0), false);
        tf.poses(lidar, &[odom], 11.5, &mut out).unwrap();
        assert!((out[0].unwrap().translation.vector.x + 2.0).abs() < 1e-9);
        assert_eq!(tf.slowest_period(lidar, &[odom]), Some(1.0));
        // Pruned behind the last cloud: an older stamp can never be answered.
        tf.keep_from(11.5);
        assert_eq!(tf.poses(lidar, &[odom], 10.5, &mut out), Err(At::Never));
        let unknown = tf.id("elsewhere");
        tf.poses(lidar, &[unknown], 11.5, &mut out).unwrap();
        assert_eq!(out[0], None);
    }
}

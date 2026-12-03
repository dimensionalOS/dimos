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

//! Graph simplification (`Config::graph_simplify`) for very long runs: a reduced pose graph whose size follows the mapped
//! area, not the run's length.
//!
//! Each keyframe gets a fixed placement once it leaves the frontier (the newest `graph_simplify_frontier_keyframes`) and an
//! adopted solve has placed it:
//! - kept: its own node in every later solve (it keeps its cloud and descriptor, so loops can still close onto it);
//! - removed: it lies within `graph_simplify_place_radius_m` of a keyframe kept on an older pass (at least
//!   `graph_simplify_pass_gap_keyframes` before it), and a closure the newest
//!   solve kept is within `graph_simplify_localized_keyframes` of it (the map has localized this stretch). It rides that
//!   kept keyframe rigidly at the offset the adopted graph gave it, its cloud and descriptor are freed, and it is no closure
//!   target any more.
//!
//! The odometry folds between consecutive kept keyframes: the steps over the removed ones between compose into one edge
//! with their variances summed (each is linear in distance and turn), so a long revisit becomes one loose edge and the map
//! is held by its closures. A closure's ends ride their nodes at the frozen offsets (one riding a single node drops out),
//! its variance grown by `graph_simplify_offset_sd_*` per riding end (the offset is the adopted graph's guess); a folded
//! closure goes to the solve only while its pair of places (the kept keyframes its ends revisit) has fewer than
//! `graph_simplify_closures_per_pair` (the rest keep their last verdict; closures between kept keyframes always go in),
//! which bounds the solve's closures by the mapped area too. The solve's nodes expand back to every keyframe.
//!
//! Past `graph_simplify_chain_fold_max_m` of folded odometry the fold is dropped and the walk rides the node the current
//! removed keyframe rides (its frozen offset adding variance to the next edge): odometry folded over hours of revisits
//! would claim far more than the drift model allows and outvote the closures.
//!
//! `graph_simplify_chain_odometry = false` instead walks the nodes removed keyframes ride: steps riding one node compose
//! into an edge from the node the walk entered on to the one it leaves for (first edge per node pair only), each frozen
//! offset end adding its variance; it keeps revisit odometry but echoes the adopted graph into the node graph.

use std::collections::{HashMap, HashSet, VecDeque};
use std::sync::Arc;

use crate::gsc_pgo::{Config, GscPgo};
use crate::mat3::{self, Mat3, Vec3};
use crate::solve::{motion_variances, Edge, Solution};
use crate::store::{Appended, Closures, KeyFrames};

/// A rigid pose (rotation, translation).
pub type Pose = (Mat3, Vec3);

pub fn compose(a: &Pose, b: &Pose) -> Pose {
    (
        mat3::mat_mul(&a.0, &b.0),
        mat3::add(&mat3::mat_vec(&a.0, &b.1), &a.1),
    )
}

pub fn invert(a: &Pose) -> Pose {
    let back = mat3::transpose(&a.0);
    (back, mat3::mat_vec(&back, &a.1).map(|v| -v))
}

fn identity() -> Pose {
    (mat3::identity(), [0.0; 3])
}

/// Where a decided keyframe is in the reduced graph.
#[derive(Clone, Copy, Debug)]
pub enum Placement {
    /// Its own node (index into the kept nodes).
    Node(usize),
    /// Rides node `node` at `offset` (its pose = node's pose * offset), known to within `spread`; `place` is the node of
    /// the kept keyframe it revisits (the per-pair closure cap counts by it).
    Anchored {
        node: usize,
        offset: Pose,
        spread: Spread,
        place: usize,
    },
}

/// How well a riding keyframe's offset is known: the odometry distance (m) and turn (rad) it was carried over from the
/// node, and whether it starts from a frozen offset (the adopted graph's guess, `graph_simplify_offset_sd_*`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Spread {
    pub distance: f64,
    pub turn: f64,
    pub frozen: bool,
}

impl Spread {
    /// Its variances in `Edge` order (rotation, then translation).
    pub fn variances(&self, config: &Config) -> [f64; 6] {
        let [xy, z, yaw, tilt] = motion_variances(config, self.distance, self.turn);
        let (rotation, translation) = if self.frozen {
            (
                config.graph_simplify_offset_sd_rad.powi(2),
                config.graph_simplify_offset_sd_m.powi(2),
            )
        } else {
            (0.0, 0.0)
        };
        [
            tilt + rotation,
            tilt + rotation,
            yaw + rotation,
            xy + translation,
            xy + translation,
            z + translation,
        ]
    }
}

impl Placement {
    pub fn node_and_offset(&self) -> (usize, Pose) {
        match *self {
            Placement::Node(node) => (node, identity()),
            Placement::Anchored { node, offset, .. } => (node, offset),
        }
    }
}

/// An odometry edge between two nodes: the composed relative pose and the distance and turn it spans.
#[derive(Clone, Copy, Debug)]
pub struct FoldedEdge {
    pub from: usize,
    pub to: usize,
    pub relative: Pose,
    pub distance: f64,
    pub turn: f64,
    /// Ends reached through a frozen offset (0-2): each adds the offset's variance (`graph_simplify_offset_sd_*`).
    pub anchored_ends: u32,
}

impl FoldedEdge {
    /// As a solve edge, its variances the reported odometry's over its distance and turn times `noise`.
    pub fn edge(&self, config: &Config, noise: [f64; 4]) -> Edge {
        let [xy, z, yaw, tilt]: [f64; 4] = {
            let v = motion_variances(config, self.distance, self.turn);
            std::array::from_fn(|c| v[c] * noise[c])
        };
        let mut variances = [tilt, tilt, yaw, xy, xy, z];
        add_offset_variances(&mut variances, config, self.anchored_ends);
        Edge {
            from: self.from,
            to: self.to,
            rotation: self.relative.0,
            translation: self.relative.1,
            variances,
            noise: None,
        }
    }
}

/// Add `ends` frozen offsets' variances (rotation, then translation, in `Edge` order) to an edge's.
fn add_offset_variances(variances: &mut [f64; 6], config: &Config, ends: u32) {
    let (rotation, translation) = (
        config.graph_simplify_offset_sd_rad.powi(2),
        config.graph_simplify_offset_sd_m.powi(2),
    );
    for (axis, variance) in variances.iter_mut().enumerate() {
        *variance += ends as f64 * if axis < 3 { rotation } else { translation };
    }
}

/// The chain walk at the newest decided keyframe: the node it rides, its offset there, distance and turn since entering.
#[derive(Clone, Copy, Debug)]
struct Walk {
    node: usize,
    offset: Pose,
    distance: f64,
    turn: f64,
    /// It entered the node through a frozen offset (a removed keyframe), not as the node itself.
    anchored: bool,
}

/// The reduced graph's state (see the module).
#[derive(Default)]
pub struct GraphSimplify {
    /// Placement per decided keyframe (the first `placements.len()`), and the keyframe of each kept node.
    pub(crate) placements: Appended<Placement>,
    pub(crate) kept: Appended<usize>,
    /// Kept keyframes per place cell (`graph_simplify_place_radius_m` cubes), for the nearest-kept lookup.
    cells: HashMap<[i64; 3], Vec<usize>>,
    walk: Option<Walk>,
    /// Folded odometry among kept nodes, and the node pairs it already joins.
    pub(crate) edges: Vec<FoldedEdge>,
    pairs: HashSet<(usize, usize)>,
    /// Ends of the closures the newest adopted solve kept, sorted (the localized test).
    localizing: Vec<usize>,
    /// Removed keyframes waiting for every snapshot that could still read their cloud (FIFO).
    pending_release: VecDeque<(usize, Arc<()>)>,
    pub(crate) removed: usize,
    /// The newest simplified solve's (nodes, closures).
    pub(crate) last_solve: (usize, usize),
}

/// The step from keyframe `from` to `to` (odometry frame): relative pose, distance, turn.
pub fn odometry_step(key_poses: &KeyFrames, from: usize, to: usize) -> (Pose, f64, f64) {
    let (a, b) = (key_poses.fixed(from), key_poses.fixed(to));
    let back = mat3::transpose(&a.rotation_local);
    (
        (
            mat3::mat_mul(&back, &b.rotation_local),
            mat3::mat_vec(
                &back,
                &mat3::sub(&b.translation_local, &a.translation_local),
            ),
        ),
        mat3::norm(&mat3::sub(&b.translation_local, &a.translation_local)),
        mat3::angular_distance(&a.rotation_local, &b.rotation_local),
    )
}

fn cell(position: &Vec3, size: f64) -> [i64; 3] {
    position.map(|v| (v / size).floor() as i64)
}

impl GraphSimplify {
    /// Decided keyframes (every one below this has its placement).
    pub fn decided(&self) -> usize {
        self.placements.len()
    }
    /// Nodes a solve over `keyframes` keyframes has: the kept ones plus the undecided frontier.
    pub fn nodes(&self, keyframes: usize) -> usize {
        self.kept.len() + keyframes.saturating_sub(self.decided())
    }
    /// Keyframe `k`'s node and its offset there in a solve over keyframes up to the newest (frontier ones are their own).
    pub fn place(&self, k: usize) -> (usize, Pose) {
        if k < self.decided() {
            self.placements[k].node_and_offset()
        } else {
            (self.kept.len() + k - self.decided(), identity())
        }
    }
    /// Advance the chain walk over decided keyframe `k` placed at `placement`, folding the step into it.
    /// Place decided keyframe `k` and advance the chain walk over it: `kept` its new node, else `place` the node and frozen
    /// offset of the kept keyframe it may ride. `chain` (`graph_simplify_chain_odometry`, its fold limit in m): a removed
    /// keyframe rides the walk's node by odometry and the steps fold between consecutive kept keyframes; else it rides
    /// `place` and the walk follows the nodes ridden.
    pub(crate) fn place_next(
        &mut self,
        key_poses: &KeyFrames,
        k: usize,
        kept: Option<usize>,
        place: Option<(usize, Pose)>,
        chain: Option<f64>,
    ) -> Placement {
        let frozen = Spread {
            frozen: true,
            ..Spread::default()
        };
        let placement = match (kept, place) {
            (Some(node), _) => Placement::Node(node),
            (None, Some((node, offset))) => Placement::Anchored {
                node,
                offset,
                spread: frozen,
                place: node,
            },
            (None, None) => unreachable!("a keyframe is kept or rides a place"),
        };
        let Some(walk) = self.walk else {
            let (node, offset) = placement.node_and_offset();
            self.walk = Some(Walk {
                node,
                offset,
                distance: 0.0,
                turn: 0.0,
                anchored: kept.is_none(),
            });
            return placement;
        };
        let (step, distance, turn) = odometry_step(key_poses, k - 1, k);
        let reached = compose(&walk.offset, &step);
        let (distance, turn) = (walk.distance + distance, walk.turn + turn);
        if let (Some(fold_max_m), None, Some((node, offset))) = (chain, kept, place) {
            // past fold_max_m of folded odometry the walk drops it and rides this keyframe's place (no edge): odometry
            // folded over a long revisit would claim far more than the drift model allows and outvote the closures
            let walk = if distance > fold_max_m {
                Walk {
                    node,
                    offset,
                    distance: 0.0,
                    turn: 0.0,
                    anchored: true,
                }
            } else {
                Walk {
                    offset: reached,
                    distance,
                    turn,
                    ..walk
                }
            };
            self.walk = Some(walk);
            return Placement::Anchored {
                place: node,
                node: walk.node,
                offset: walk.offset,
                spread: Spread {
                    distance: walk.distance,
                    turn: walk.turn,
                    frozen: walk.anchored,
                },
            };
        }
        let (node, offset) = placement.node_and_offset();
        let anchored = kept.is_none();
        if node == walk.node {
            self.walk = Some(Walk {
                offset: reached,
                distance,
                turn,
                ..walk
            });
            return placement;
        }
        // leaving the node: one edge from the entry node to this one over every step since entering, unless both ends are
        // frozen offsets (that edge would only echo the adopted graph between two old nodes)
        let pair = (walk.node.min(node), walk.node.max(node));
        if !(walk.anchored && anchored) && self.pairs.insert(pair) {
            self.edges.push(FoldedEdge {
                from: walk.node,
                to: node,
                relative: compose(&reached, &invert(&offset)),
                distance,
                turn,
                anchored_ends: walk.anchored as u32 + anchored as u32,
            });
        }
        self.walk = Some(Walk {
            node,
            offset,
            distance: 0.0,
            turn: 0.0,
            anchored,
        });
        placement
    }
    /// The folded odometry of a solve over `keyframes` keyframes: kept edges, the walk into the frontier, the frontier chain.
    pub fn odometry(&self, key_poses: &KeyFrames, keyframes: usize) -> Vec<FoldedEdge> {
        let mut edges = self.edges.clone();
        let decided = self.decided();
        for k in decided.max(1)..keyframes {
            let (step, distance, turn) = odometry_step(key_poses, k - 1, k);
            let to = self.place(k).0;
            match (k == decided, self.walk) {
                (true, Some(walk)) => edges.push(FoldedEdge {
                    from: walk.node,
                    to,
                    relative: compose(&walk.offset, &step),
                    distance: walk.distance + distance,
                    turn: walk.turn + turn,
                    anchored_ends: walk.anchored as u32,
                }),
                _ => edges.push(FoldedEdge {
                    from: to - 1,
                    to,
                    relative: step,
                    distance,
                    turn,
                    anchored_ends: 0,
                }),
            }
        }
        edges
    }
    /// Closures as node edges (closure index, edge); one riding a single node drops out, and once a pair of places (the
    /// kept keyframes the ends are or revisit) has `graph_simplify_closures_per_pair` (0 = no cap) closures, further
    /// folded ones wait out of the solve.
    pub fn closures(
        &self,
        closures: &Closures,
        count: usize,
        config: &Config,
    ) -> Vec<(usize, Edge)> {
        let per_pair = config.graph_simplify_closures_per_pair;
        let mut per: HashMap<(usize, usize), usize> = HashMap::new();
        (0..count)
            .filter_map(|i| {
                let fixed = closures.fixed(i);
                let (target, target_offset) = self.place(fixed.target_id);
                let (source, source_offset) = self.place(fixed.source_id);
                if target == source {
                    return None;
                }
                // only a closure folded onto a node (an end removed) can be left out; one between its own keyframes always goes in
                let spreads: Vec<Spread> = [fixed.target_id, fixed.source_id]
                    .into_iter()
                    .filter_map(|k| match (k < self.decided()).then(|| self.placements[k]) {
                        Some(Placement::Anchored { spread, .. }) => Some(spread),
                        _ => None,
                    })
                    .collect();
                let ends = spreads.len();
                let place = |k: usize, node: usize| match (k < self.decided())
                    .then(|| self.placements[k])
                {
                    Some(Placement::Anchored { place, .. }) => place,
                    _ => node,
                };
                let (a, b) = (
                    place(fixed.target_id, target),
                    place(fixed.source_id, source),
                );
                let taken = per.entry((a.min(b), a.max(b))).or_default();
                if ends > 0 && per_pair > 0 && *taken >= per_pair {
                    return None;
                }
                *taken += 1;
                let relative = compose(
                    &compose(
                        &target_offset,
                        &(fixed.rotation_offset, fixed.translation_offset),
                    ),
                    &invert(&source_offset),
                );
                // the closure's noise carried through the offsets: rotation R_B φ, translation R_A δt + R_A R_m [R_Bᵀ t_B]x φ
                // (relative = A Z B⁻¹ with Z = (R_m exp(φ), t_m + δt)), plus each frozen end's spread
                let (a_rotation, b_rotation) = (target_offset.0, source_offset.0);
                let lever = mat3::mat_mul(
                    &mat3::mat_mul(&a_rotation, &fixed.rotation_offset),
                    &mat3::skew(&mat3::mat_vec(
                        &mat3::transpose(&b_rotation),
                        &source_offset.1,
                    )),
                );
                let carried =
                    crate::solve::blocks6(&b_rotation, &[[0.0; 3]; 3], &lever, &a_rotation);
                let mut covariance = crate::solve::mat6_mul(
                    &crate::solve::mat6_mul(&carried, &fixed.noise.covariance),
                    &crate::solve::transpose6(&carried),
                );
                for spread in &spreads {
                    for (axis, extra) in spread.variances(config).into_iter().enumerate() {
                        covariance[axis][axis] += extra;
                    }
                }
                let noise = crate::solve::Noise::from_covariance(&covariance)?;
                Some((
                    i,
                    Edge::correlated(target, source, relative.0, relative.1, noise),
                ))
            })
            .collect()
    }
}

/// `GscPgo::simplify_stats`.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "native", derive(serde::Serialize))]
pub struct SimplifyStats {
    pub nodes: usize,
    pub removed: usize,
    pub folded_edges: usize,
    pub solve_nodes: usize,
    pub solve_closures: usize,
    /// Removed keyframes whose clouds still wait for an older snapshot to go.
    pub awaiting_release: usize,
}

/// What a simplified solve needs to expand its node solution back to every keyframe (taken at dispatch).
pub struct Expansion {
    pub placements: Appended<Placement>,
    /// The keyframes' odometry (a snapshot), for spreading a chain-placed run's correction.
    pub key_poses: KeyFrames,
    pub kept: usize,
    pub keyframes: usize,
    /// Per solve closure, its committed closure index; the committed count and their verdicts at dispatch.
    pub closure_index: Vec<usize>,
    pub closures: Closures,
    pub closure_count: usize,
}

impl Expansion {
    fn node(&self, k: usize) -> (usize, Pose) {
        let decided = self.placements.len();
        if k < decided {
            self.placements[k].node_and_offset()
        } else {
            (self.kept + k - decided, identity())
        }
    }
    /// A run of keyframes riding a kept keyframe by odometry, up to the next one placed on its own (a node, or a place the
    /// walk reset to): the gap between where the run's odometry puts that one and where the solve put it closes along the
    /// run, by distance travelled.
    fn spread_runs(&self, poses: &mut [Pose]) {
        let decided = self.placements.len();
        let chained = |k: usize| match self.placements[k] {
            Placement::Anchored { node, spread, .. } if !spread.frozen => {
                Some((node, spread.distance))
            }
            _ => None,
        };
        let mut start = 0;
        while start < decided {
            let Some((node, _)) = chained(start) else {
                start += 1;
                continue;
            };
            let mut end = start;
            while end + 1 < decided && chained(end + 1).is_some_and(|(n, _)| n == node) {
                end += 1;
            }
            let next = end + 1;
            // the run ends at a kept keyframe, the frontier, or where the walk dropped its fold for a place (its frozen pose)
            let placed = |k: usize| match self.placements[k] {
                Placement::Node(_) => true,
                Placement::Anchored { spread, .. } => spread.frozen && spread.distance == 0.0,
            };
            if next < self.keyframes && (next >= decided || placed(next)) {
                let (step, step_distance, _) = odometry_step(&self.key_poses, end, next);
                let gap = compose(&poses[next], &invert(&compose(&poses[end], &step)));
                let total = chained(end).map_or(0.0, |(_, d)| d) + step_distance;
                let [w, x, y, z] = mat3::quat_from_mat(&gap.0);
                let sign = if w < 0.0 { -1.0 } else { 1.0 };
                for (k, pose) in poses.iter_mut().enumerate().take(end + 1).skip(start) {
                    let f = chained(k).map_or(0.0, |(_, d)| d) / total.max(f64::EPSILON);
                    // a partial correction: nlerp from identity, translation scaled
                    let q = [
                        1.0 - f + f * sign * w,
                        f * sign * x,
                        f * sign * y,
                        f * sign * z,
                    ];
                    let norm = q.iter().map(|v| v * v).sum::<f64>().sqrt();
                    let partial = (
                        mat3::mat_from_quat(&q.map(|v| v / norm)),
                        mat3::scale(&gap.1, f),
                    );
                    *pose = compose(&partial, pose);
                }
            }
            start = end + 1;
        }
    }
    /// The node solution as every keyframe's (removed ones ride their node) and every committed closure's verdict.
    pub fn expand(&self, mut solution: Solution) -> Solution {
        let mut poses: Vec<Pose> = (0..self.keyframes)
            .map(|k| {
                let (node, offset) = self.node(k);
                compose(
                    &(solution.rotations[node], solution.positions[node]),
                    &offset,
                )
            })
            .collect();
        self.spread_runs(&mut poses);
        let (rotations, positions): (Vec<Mat3>, Vec<Vec3>) = poses.into_iter().unzip();
        let covariance = std::mem::take(&mut solution.relative_position_covariance);
        if covariance.len() == solution.rotations.len() {
            solution.relative_position_covariance = (0..self.keyframes)
                .map(|k| covariance[self.node(k).0])
                .collect();
        }
        solution.rotations = rotations;
        solution.positions = positions;
        // a closure out of this solve keeps its last verdict
        let spread = |weights: &[f64]| -> Vec<f64> {
            let mut all: Vec<f64> = (0..self.closure_count)
                .map(|i| self.closures.weight(i))
                .collect();
            for (&index, &weight) in self.closure_index.iter().zip(weights) {
                all[index] = weight;
            }
            all
        };
        solution.closure_weights = spread(&solution.closure_weights);
        if let Some(trace) = &mut solution.trace {
            trace.gnc_weights = spread(&trace.gnc_weights);
        }
        solution
    }
}

impl GscPgo {
    /// Whether `graph_simplify` is on.
    pub(crate) fn simplifying(&self) -> bool {
        self.config.graph_simplify
    }
    /// Decide every keyframe that has left the frontier, then free the clouds no snapshot can read any more.
    pub(crate) fn simplify_step(&mut self) {
        if !self.simplifying() {
            return;
        }
        let frontier = self.config.graph_simplify_frontier_keyframes.max(1);
        // a keyframe is decided from the pose an adopted solve gave it, never from its odometry ride
        while self.simplify.decided() + frontier < self.key_poses.len()
            && self.simplify.decided() < self.key_poses.solved_len()
        {
            self.decide(self.simplify.decided());
        }
        self.release_simplified();
    }
    /// Place keyframe `k` (see the module) from the adopted graph.
    fn decide(&mut self, k: usize) {
        let radius = self.config.graph_simplify_place_radius_m.max(1e-3);
        let pass_gap = self.config.graph_simplify_pass_gap_keyframes;
        let localized_within = self.config.graph_simplify_localized_keyframes;
        let here = self.key_poses.global(k);
        let localized = {
            let localizing = &self.simplify.localizing;
            let first = localizing.partition_point(|&end| end + localized_within < k);
            localizing
                .get(first)
                .is_some_and(|&end| end <= k + localized_within)
        };
        // the nearest keyframe kept on an older pass within the place radius
        let anchor = if localized && k > 0 {
            let centre = cell(&here.1, radius);
            let mut best: Option<(f64, usize)> = None;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let key = [centre[0] + dx, centre[1] + dy, centre[2] + dz];
                        for &kept in self.simplify.cells.get(&key).into_iter().flatten() {
                            if kept + pass_gap >= k {
                                continue;
                            }
                            let d = mat3::norm(&mat3::sub(&self.key_poses.position(kept), &here.1));
                            if d <= radius && best.is_none_or(|(b, i)| (d, kept) < (b, i)) {
                                best = Some((d, kept));
                            }
                        }
                    }
                }
            }
            best.map(|(_, kept)| kept)
        } else {
            None
        };
        let (kept, place) = match anchor {
            Some(kept) => {
                let node = match self.simplify.placements[kept] {
                    Placement::Node(node) => node,
                    Placement::Anchored { .. } => {
                        unreachable!("only kept keyframes are in the place cells")
                    }
                };
                let offset = compose(&invert(&self.key_poses.global(kept)), &here);
                let guard = self.key_poses.remove(k);
                self.simplify.pending_release.push_back((k, guard));
                self.scan_context_ring_keys[k] = Vec::new();
                self.simplify.removed += 1;
                (None, Some((node, offset)))
            }
            None => {
                let node = self.simplify.kept.len();
                self.simplify.kept.push(k);
                self.simplify
                    .cells
                    .entry(cell(&here.1, radius))
                    .or_default()
                    .push(k);
                (Some(node), None)
            }
        };
        let chain = self
            .config
            .graph_simplify_chain_odometry
            .then_some(self.config.graph_simplify_chain_fold_max_m);
        let placement = self
            .simplify
            .place_next(&self.key_poses, k, kept, place, chain);
        self.simplify.placements.push(placement);
    }
    /// Free removed keyframes' clouds in removal order once no snapshot from before their removal is left.
    fn release_simplified(&mut self) {
        while let Some((k, guard)) = self.simplify.pending_release.front() {
            if Arc::strong_count(guard) > 1 {
                return;
            }
            self.key_poses.release(*k);
            self.keyframe_clouds.forget(*k);
            self.simplify.pending_release.pop_front();
        }
    }
    /// After an adoption: the ends of the closures it kept localize the keyframes near them.
    pub(crate) fn simplify_note_adoption(&mut self) {
        if !self.simplifying() {
            return;
        }
        let mut ends: Vec<usize> = self
            .committed_closures
            .iter()
            .filter(|c| c.gnc_weight > 0.5)
            .flat_map(|c| [c.source_id, c.target_id])
            .collect();
        ends.sort_unstable();
        ends.dedup();
        self.simplify.localizing = ends;
        self.simplify_step();
    }
    /// The reduced graph over the keyframes so far: nodes, removed keyframes, folded odometry edges, and the newest
    /// solve's nodes and closures.
    pub fn simplify_stats(&self) -> SimplifyStats {
        SimplifyStats {
            nodes: self.simplify.nodes(self.key_poses.len()),
            removed: self.simplify.removed,
            folded_edges: self.simplify.edges.len(),
            solve_nodes: self.simplify.last_solve.0,
            solve_closures: self.simplify.last_solve.1,
            awaiting_release: self.simplify.pending_release.len(),
        }
    }
}

#[cfg(test)]
mod tests;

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

//! Messages, packed records and dump files the native binaries send/write, plus the inbound PointCloud2 parser.

use std::io::Write;
use std::path::Path;

use crate::gsc_pgo::{ClosureEdgeEvent, ClosureEdgeState, CLOSURE_EDGE_RECORD_BYTES};
use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::PointCloud;
use crate::store::KeyFrames;
use dimos_module::lcm_msgs::geometry_msgs::{Point, Pose, PoseStamped, Quaternion};
use dimos_module::lcm_msgs::gsc_msgs::{
    ClosureEdge, ClosureEdgeArray, Keyframe, KeyframeArray, LoopClosureEvent, PoseChange,
};
use dimos_module::lcm_msgs::nav_msgs::{Odometry, Path as PosePath};
use dimos_module::lcm_msgs::sensor_msgs::{PointCloud2, PointField};
use dimos_module::lcm_msgs::std_msgs::{Header, Time};

/// Bytes per pose-change dump record: a keyframe record (`put_keyframe_record`) then the delta (xyz, qxyzw as f32).
const POSE_CHANGE_RECORD_BYTES: usize = KEYFRAME_RECORD_BYTES + std::mem::size_of::<[f32; 7]>();
/// Bytes per `put_keyframe_record`: x, y, z (f32), node_id (u32), ts (f64), qx, qy, qz, qw (f32).
const KEYFRAME_RECORD_BYTES: usize =
    std::mem::size_of::<[f32; 7]>() + std::mem::size_of::<u32>() + std::mem::size_of::<f64>();

pub fn make_header(frame_id: &str, ts: f64) -> Header {
    let stamp = Time {
        sec: ts as i32,
        nsec: ((ts - (ts as i32) as f64) * 1e9) as i32,
    };
    Header {
        seq: 0,
        stamp,
        frame_id: frame_id.to_string(),
    }
}

fn quaternion(rotation: &Mat3) -> Quaternion {
    let [w, x, y, z] = mat3::quat_from_mat(rotation);
    Quaternion { x, y, z, w }
}

/// Named locations (name, heading, position) in `frame_id` as one InteractiveMarkerUpdate list (PremapModule's form).
pub fn build_named_locations(
    locations: &[(String, Mat3, Vec3)],
    ts: f64,
    frame_id: &str,
    revision: i64,
) -> dimos_module::lcm_msgs::visualization_msgs::InteractiveMarkerUpdate {
    dimos_module::lcm_msgs::visualization_msgs::InteractiveMarkerUpdate {
        server_id: "gsc_pgo".to_string(),
        seq_num: revision,
        r#type: dimos_module::lcm_msgs::visualization_msgs::InteractiveMarkerUpdate::UPDATE as u8,
        poses: locations
            .iter()
            .map(|(name, rotation, position)| {
                dimos_module::lcm_msgs::visualization_msgs::InteractiveMarkerPose {
                    header: make_header(frame_id, ts),
                    pose: dimos_module::lcm_msgs::geometry_msgs::Pose {
                        position: Point {
                            x: position[0],
                            y: position[1],
                            z: position[2],
                        },
                        orientation: quaternion(rotation),
                    },
                    name: name.clone(),
                }
            })
            .collect(),
        ..Default::default()
    }
}

pub fn build_odometry(
    rotation: &Mat3,
    translation: &Vec3,
    ts: f64,
    frame_id: &str,
    child_frame_id: &str,
) -> Odometry {
    let mut odom = Odometry {
        header: make_header(frame_id, ts),
        child_frame_id: child_frame_id.to_string(),
        ..Default::default()
    };
    odom.pose.pose.position = Point {
        x: translation[0],
        y: translation[1],
        z: translation[2],
    };
    odom.pose.pose.orientation = quaternion(rotation);
    odom
}

/// One little-endian keyframe record (40 B): x, y, z (f32), node_id (u32), ts (f64), qx, qy, qz, qw (f32).
fn put_keyframe_record(
    data: &mut Vec<u8>,
    id: usize,
    ts: f64,
    rotation: &Mat3,
    translation: &Vec3,
) {
    let q = mat3::quat_from_mat(rotation);
    for v in translation {
        data.extend_from_slice(&(*v as f32).to_le_bytes());
    }
    data.extend_from_slice(&(id as u32).to_le_bytes());
    data.extend_from_slice(&ts.to_le_bytes());
    for v in [q[1], q[2], q[3], q[0]] {
        data.extend_from_slice(&(v as f32).to_le_bytes());
    }
}

fn pose_of(rotation: &Mat3, translation: &Vec3) -> Pose {
    Pose {
        position: Point {
            x: translation[0],
            y: translation[1],
            z: translation[2],
        },
        orientation: quaternion(rotation),
    }
}

/// new_keyframe: keyframes `range` at their raw odometry pose, each with its `scan_box`.
pub fn build_new_keyframes(
    key_poses: &KeyFrames,
    range: std::ops::Range<usize>,
    ts: f64,
    frame_id: &str,
) -> KeyframeArray {
    let keyframes = range
        .map(|k| {
            let kp = key_poses.get(k);
            let [min_x, min_y, min_z, max_x, max_y, max_z] = key_poses.scan_box(k).map(f64::from);
            Keyframe {
                node_id: k as i32,
                ts: kp.time,
                pose: pose_of(&kp.rotation_local, &kp.translation_local),
                scan_min: Point {
                    x: min_x,
                    y: min_y,
                    z: min_z,
                },
                scan_max: Point {
                    x: max_x,
                    y: max_y,
                    z: max_z,
                },
            }
        })
        .collect();
    KeyframeArray {
        header: make_header(frame_id, ts),
        keyframes,
    }
}

/// A cloud's points as an x, y, z float32 PointCloud2 (`keyframe_cloud`), stamped `sec`/`nsec` so the receiver rebuilds the keyframe's time bit for bit.
pub fn build_xyz_cloud(cloud: &[[f32; 3]], sec: i32, nsec: u32, frame_id: &str) -> PointCloud2 {
    let data = cloud
        .iter()
        .flatten()
        .flat_map(|value| value.to_le_bytes())
        .collect();
    let fields = ["x", "y", "z"]
        .iter()
        .zip(0..)
        .map(|(name, i)| PointField {
            name: (*name).into(),
            offset: i * std::mem::size_of::<f32>() as i32,
            datatype: PointField::FLOAT32 as u8,
            count: 1,
        })
        .collect();
    let point_step = std::mem::size_of::<[f32; 3]>() as i32;
    let width = cloud.len() as i32;
    let mut header = make_header(frame_id, 0.0);
    header.stamp = Time {
        sec,
        nsec: nsec as i32,
    };
    PointCloud2 {
        header,
        height: 1,
        width,
        fields,
        is_bigendian: false,
        point_step,
        row_step: point_step * width,
        data,
        is_dense: true,
    }
}

/// pose_graph: every keyframe at its current pose, in node order (a pose's index is its node id), stamped with its time.
pub fn build_pose_graph(key_poses: &KeyFrames, ts: f64, frame_id: &str) -> PosePath {
    PosePath {
        header: make_header(frame_id, ts),
        poses: key_poses
            .iter()
            .map(|kp| PoseStamped {
                header: make_header(frame_id, kp.time),
                pose: pose_of(&kp.rotation_global, &kp.translation_global),
            })
            .collect(),
    }
}

/// loop_closure_event from `HeardPoses::take_changes`, plus `version` and each keyframe's newest `closed_with`.
pub fn build_loop_closure_event(
    changes: &[KeyframeChange],
    version: u32,
    closed_pairs: &[(usize, usize)],
    ts: f64,
    frame_id: &str,
) -> LoopClosureEvent {
    let mut closed_with = vec![PoseChange::CLOSED_WITH_NONE; changes.len()];
    for &(a, b) in closed_pairs {
        if a < changes.len() && b < changes.len() {
            closed_with[a] = b as i32;
            closed_with[b] = a as i32;
        }
    }
    LoopClosureEvent {
        header: make_header(frame_id, ts),
        version: version as i32,
        changes: changes
            .iter()
            .zip(closed_with)
            .map(|(change, closed_with)| PoseChange {
                node_id: change.id as i32,
                ts: change.time,
                before: pose_of(&change.pre_rotation, &change.pre_translation),
                delta: pose_of(&change.rotation_delta, &change.translation_delta),
                closed_with,
            })
            .collect(),
    }
}

/// What one graph snapshot publishes: new keyframes, a loop_closure_event (with raw pose changes), and the pose graph if asked.
#[derive(Default)]
pub struct GraphMessages {
    pub new_keyframe: Option<KeyframeArray>,
    pub loop_closure_event: Option<LoopClosureEvent>,
    pub pose_graph: Option<PosePath>,
}

/// The graph outputs' memory across snapshots: keyframes sent, poses heard, events sent, closures reported.
pub struct GraphOutputs {
    heard: HeardPoses,
    keyframes_sent: usize,
    version: u32,
    closures_reported: usize,
}

impl GraphOutputs {
    /// Outputs sending a loop_closure_event only past the config's `event_min_shift_m` / `event_min_turn_rad`.
    pub fn new(config: &crate::gsc_pgo::Config) -> GraphOutputs {
        GraphOutputs {
            heard: HeardPoses::new(config.event_min_shift_m, config.event_min_turn_rad),
            keyframes_sent: 0,
            version: 0,
            closures_reported: 0,
        }
    }

    /// This snapshot's messages (`pose_graph_requested` or-ed over skipped ones); new closures ride the next event that moves.
    /// `frame_id` is the corrected map frame (pose_graph, loop_closure_event); `odom_frame` holds new_keyframe's raw poses.
    pub fn step(
        &mut self,
        key_poses: &KeyFrames,
        closures: &crate::store::Closures,
        pose_graph_requested: bool,
        ts: f64,
        frame_id: &str,
        odom_frame: &str,
    ) -> GraphMessages {
        let mut out = GraphMessages::default();
        if key_poses.len() > self.keyframes_sent {
            out.new_keyframe = Some(build_new_keyframes(
                key_poses,
                self.keyframes_sent..key_poses.len(),
                ts,
                odom_frame,
            ));
            self.keyframes_sent = key_poses.len();
        }
        self.heard.add_new(key_poses);
        if let Some(changes) = self.heard.take_changes(key_poses) {
            self.version += 1;
            let closed_pairs: Vec<(usize, usize)> = (self.closures_reported..closures.len())
                .map(|i| closures.fixed(i))
                .map(|c| (c.source_id, c.target_id))
                .collect();
            self.closures_reported = closures.len();
            out.loop_closure_event = Some(build_loop_closure_event(
                &changes,
                self.version,
                &closed_pairs,
                ts,
                frame_id,
            ));
        }
        if pose_graph_requested {
            out.pose_graph = Some(build_pose_graph(key_poses, ts, frame_id));
        }
        out
    }
}

/// One keyframe's move since consumers last heard it: its pose then (`pre_*`), and the delta (post = delta * pre).
pub struct KeyframeChange {
    pub id: usize,
    pub time: f64,
    pub pre_rotation: Mat3,
    pub pre_translation: Vec3,
    pub rotation_delta: Mat3,
    pub translation_delta: Vec3,
}

/// Each keyframe's pose as fast-reform consumers last heard it, and the move (m, rad) worth telling them.
pub struct HeardPoses {
    poses: Vec<(Mat3, Vec3)>,
    min_shift_m: f64,
    min_turn_rad: f64,
}

impl HeardPoses {
    pub fn new(min_shift_m: f64, min_turn_rad: f64) -> HeardPoses {
        HeardPoses {
            poses: Vec::new(),
            min_shift_m,
            min_turn_rad,
        }
    }

    /// Keyframes added since the last call: consumers hold their scans where the current offset put them.
    pub fn add_new(&mut self, key_poses: &KeyFrames) {
        self.poses
            .extend((self.poses.len()..key_poses.len()).map(|k| key_poses.global(k)));
    }

    /// Per keyframe moved past min_shift_m / min_turn_rad since last heard: pre-pose + delta (post = delta * pre); small moves accumulate.
    pub fn take_changes(&mut self, key_poses: &KeyFrames) -> Option<Vec<KeyframeChange>> {
        let moved = key_poses
            .iter()
            .zip(&self.poses)
            .any(|(kp, (rotation, translation))| {
                let shift = mat3::sub(&kp.translation_global, translation);
                let turn = mat3::mat_mul(&kp.rotation_global, &mat3::transpose(rotation));
                mat3::norm(&shift) > self.min_shift_m
                    || mat3::rotation_angle(&turn) > self.min_turn_rad
            });
        if !moved {
            return None;
        }
        let mut changes = Vec::with_capacity(self.poses.len().min(key_poses.len()));
        for (id, ((pre_rotation, pre_translation), post)) in
            self.poses.iter().zip(key_poses.iter()).enumerate()
        {
            let rotation_delta =
                mat3::mat_mul(&post.rotation_global, &mat3::transpose(pre_rotation));
            let translation_delta = mat3::sub(
                &post.translation_global,
                &mat3::mat_vec(&rotation_delta, pre_translation),
            );
            changes.push(KeyframeChange {
                id,
                time: post.time,
                pre_rotation: *pre_rotation,
                pre_translation: *pre_translation,
                rotation_delta,
                translation_delta,
            });
        }
        self.poses = key_poses
            .iter()
            .map(|kp| (kp.rotation_global, kp.translation_global))
            .collect();
        Some(changes)
    }
}

/// Append one `take_changes` to a pose-change dump (`<keyframes>.closures`): f64 ts, u32 record count, the records.
pub fn append_pose_changes(
    file: &mut impl Write,
    ts: f64,
    changes: &[KeyframeChange],
) -> std::io::Result<()> {
    let mut bytes = Vec::with_capacity(
        std::mem::size_of::<f64>()
            + std::mem::size_of::<u32>()
            + changes.len() * POSE_CHANGE_RECORD_BYTES,
    );
    bytes.extend_from_slice(&ts.to_le_bytes());
    bytes.extend_from_slice(&(changes.len() as u32).to_le_bytes());
    for change in changes {
        put_keyframe_record(
            &mut bytes,
            change.id,
            change.time,
            &change.pre_rotation,
            &change.pre_translation,
        );
        let q = mat3::quat_from_mat(&change.rotation_delta);
        for v in change.translation_delta {
            bytes.extend_from_slice(&(v as f32).to_le_bytes());
        }
        for v in [q[1], q[2], q[3], q[0]] {
            bytes.extend_from_slice(&(v as f32).to_le_bytes());
        }
    }
    file.write_all(&bytes)
}

/// Atomically write per keyframe 15 LE f64s: ts, local xyz + qxyzw, global xyz + qxyzw.
pub fn write_keyframes(path: &Path, key_poses: &KeyFrames) -> std::io::Result<()> {
    let mut bytes = Vec::with_capacity(key_poses.len() * std::mem::size_of::<[f64; 15]>());
    for kp in key_poses.iter() {
        let mut values = vec![kp.time];
        for (rotation, translation) in [
            (&kp.rotation_local, &kp.translation_local),
            (&kp.rotation_global, &kp.translation_global),
        ] {
            let q = mat3::quat_from_mat(rotation);
            values.extend_from_slice(translation);
            values.extend_from_slice(&[q[1], q[2], q[3], q[0]]);
        }
        for v in values {
            bytes.extend_from_slice(&v.to_le_bytes());
        }
    }
    let mut tmp = path.as_os_str().to_owned();
    tmp.push(".tmp");
    std::fs::write(&tmp, bytes)?;
    std::fs::rename(&tmp, path)
}

/// Closure-edge events as packed records (see `ClosureEdgeEvent::put_record`).
pub fn closure_edge_records(events: &[ClosureEdgeEvent], key_poses: &KeyFrames) -> Vec<u8> {
    let mut data = Vec::with_capacity(events.len() * CLOSURE_EDGE_RECORD_BYTES);
    for event in events {
        event.put_record(&mut data, key_poses);
    }
    data
}

/// closure_edges: one per lifecycle event, with both keyframes' current positions (NaN for one not in the graph).
pub fn build_closure_edges(
    events: &[ClosureEdgeEvent],
    key_poses: &KeyFrames,
    ts: f64,
    frame_id: &str,
) -> ClosureEdgeArray {
    let at = |id: usize| {
        let [x, y, z] = if id < key_poses.len() {
            key_poses.position(id)
        } else {
            [f64::NAN; 3]
        };
        Point { x, y, z }
    };
    ClosureEdgeArray {
        header: make_header(frame_id, ts),
        edges: events
            .iter()
            .map(|event| ClosureEdge {
                source_id: event.source_id as i32,
                target_id: event.target_id as i32,
                source: at(event.source_id),
                target: at(event.target_id),
                state: match event.state {
                    ClosureEdgeState::Proposed => ClosureEdge::PROPOSED,
                    ClosureEdgeState::GateRejected => ClosureEdge::GATE_REJECTED,
                    ClosureEdgeState::Committed => ClosureEdge::COMMITTED,
                    ClosureEdgeState::Accepted => ClosureEdge::ACCEPTED,
                    ClosureEdgeState::Rejected => ClosureEdge::REJECTED,
                    ClosureEdgeState::Applied => ClosureEdge::APPLIED,
                },
                confidence: event.confidence,
                yank_stdevs: event.yank_stdevs,
                ts: event.time,
            })
            .collect(),
    }
}

#[derive(Debug)]
pub struct ExtractError(String);
impl std::fmt::Display for ExtractError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.0)
    }
}

/// Parse a PointCloud2's x/y/z (assumed float32) into points; other fields are dropped.
pub fn extract_xyz(msg: &PointCloud2) -> Result<PointCloud, ExtractError> {
    let mut ox = None;
    let mut oy = None;
    let mut oz = None;
    for f in &msg.fields {
        match f.name.as_str() {
            "x" => ox = Some(f.offset as usize),
            "y" => oy = Some(f.offset as usize),
            "z" => oz = Some(f.offset as usize),
            _ => {}
        }
    }
    let (ox, oy, oz) = match (ox, oy, oz) {
        (Some(a), Some(b), Some(c)) => (a, b, c),
        _ => return Err(ExtractError("missing x/y/z fields".into())),
    };
    let step = msg.point_step as usize;
    if step == 0 {
        return Err(ExtractError("zero point_step".into()));
    }
    let num_points = (msg.width as usize) * (msg.height as usize);
    let data = &msg.data;
    let mut out = Vec::with_capacity(num_points);
    for i in 0..num_points {
        let base = i * step;
        if base + step > data.len() {
            break;
        }
        let read = |off: usize| -> f32 {
            let b = &data[base + off..base + off + 4];
            f32::from_le_bytes([b[0], b[1], b[2], b[3]])
        };
        out.push([read(ox), read(oy), read(oz)]);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::store::KeyFixed;

    #[test]
    fn take_changes_sends_nothing_for_an_unmoved_non_orthonormal_keyframe() {
        // what an unnormalized odometry quaternion used to make: its trace alone reads a phantom ~1.75 mrad turn
        let rotation = mat3::mat_from_quat(&mat3::tests::short_quat());
        let mut key_poses = KeyFrames::default();
        key_poses.push(KeyFixed::new(rotation, [1.0, 2.0, 0.0], 0.0, None));
        let mut heard = HeardPoses::new(0.04, 1e-3);
        heard.add_new(&key_poses);
        assert!(heard.take_changes(&key_poses).is_none());
    }
}

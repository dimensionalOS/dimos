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

//! Minimal memory2 SQLite reader: stream `S` is tables `"S"` and `"S_blob"`, each blob an LCM message decoded by trying each type.

use crate::mat3::{self, Mat3, Vec3};
use crate::publish::extract_xyz;
use dimos_module::lcm_msgs::geometry_msgs::PoseStamped;
use dimos_module::lcm_msgs::nav_msgs::Odometry;
use dimos_module::lcm_msgs::sensor_msgs::PointCloud2;
use dimos_module::lcm_msgs::tf2_msgs::TFMessage;
use rusqlite::Connection;

/// World pose at a timestamp: `frame_id` is its parent frame, `child_frame_id` the frame it moves (empty for PoseStamped).
pub struct OdomRow {
    pub ts: f64,
    pub translation: Vec3,
    pub rotation: Mat3,
    pub quaternion_xyzw: [f64; 4],
    pub frame_id: String,
    pub child_frame_id: String,
}

/// One lidar scan: xyz points (intensity dropped) at a timestamp.
pub struct ScanRow {
    pub ts: f64,
    pub points: Vec<[f32; 3]>,
    pub frame_id: String,
}

/// `name` as an SQL identifier: double-quoted, with any `"` inside doubled, so a table name from the file cannot end the quote.
pub(crate) fn quote_ident(name: &str) -> Result<String, String> {
    if name.contains('\0') {
        return Err(format!("table name {name:?} contains a NUL byte"));
    }
    Ok(format!("\"{}\"", name.replace('"', "\"\"")))
}

/// Each `(ts, blob)` of a stream, in time order, through `decode`; rows it returns `None` for (e.g. corrupt) are skipped.
pub(crate) fn read_stream<T>(
    connection: &Connection,
    stream: &str,
    mut decode: impl FnMut(f64, &[u8]) -> Option<T>,
) -> Result<Vec<T>, String> {
    let mut out = Vec::new();
    for_each_row(connection, stream, f64::INFINITY, |ts, data| {
        if let Some(value) = decode(ts, data) {
            out.push(value);
        }
        Ok(())
    })?;
    Ok(out)
}

/// Call `visit` with every row's (ts, blob) in time order, one row in memory at a time.
fn for_each_row(
    connection: &Connection,
    stream: &str,
    until_s: f64,
    mut visit: impl FnMut(f64, &[u8]) -> Result<(), String>,
) -> Result<(), String> {
    let table = quote_ident(stream)?;
    let blob_table = quote_ident(&format!("{stream}_blob"))?;
    // sort only the small metadata, then fetch each blob by id: sorting joined blobs spills the stream to a temp b-tree (GBs)
    let sql = format!("SELECT id, ts FROM {table} ORDER BY ts");
    let mut statement = connection
        .prepare(&sql)
        .map_err(|error| error.to_string())?;
    let mut rows = statement.query([]).map_err(|error| error.to_string())?;
    let mut blob_statement = connection
        .prepare(&format!("SELECT data FROM {blob_table} WHERE id = ?1"))
        .map_err(|error| error.to_string())?;
    let mut first_ts = None;
    while let Some(row) = rows.next().map_err(|error| error.to_string())? {
        let id: i64 = row.get(0).map_err(|error| error.to_string())?;
        let ts: f64 = row.get(1).map_err(|error| error.to_string())?;
        // rows come in time order: past `until_s` of the stream there is nothing more to visit
        if ts - *first_ts.get_or_insert(ts) > until_s {
            break;
        }
        let mut blob_rows = blob_statement
            .query([id])
            .map_err(|error| error.to_string())?;
        if let Some(blob_row) = blob_rows.next().map_err(|error| error.to_string())? {
            let data = blob_row.get_ref(0).map_err(|error| error.to_string())?;
            visit(ts, data.as_blob().map_err(|error| error.to_string())?)?;
        }
    }
    Ok(())
}

fn odom_from_odometry(ts: f64, message: &Odometry) -> OdomRow {
    let pose = &message.pose.pose;
    odom_from_pose(
        ts,
        [pose.position.x, pose.position.y, pose.position.z],
        [
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ],
        message.header.frame_id.clone(),
        message.child_frame_id.clone(),
    )
}

fn odom_from_pose_stamped(ts: f64, message: &PoseStamped) -> OdomRow {
    let pose = &message.pose;
    odom_from_pose(
        ts,
        [pose.position.x, pose.position.y, pose.position.z],
        [
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ],
        message.header.frame_id.clone(),
        String::new(),
    )
}

fn odom_from_pose(
    ts: f64,
    translation: Vec3,
    quaternion_xyzw: [f64; 4],
    frame_id: String,
    child_frame_id: String,
) -> OdomRow {
    let [qx, qy, qz, qw] = quaternion_xyzw;
    OdomRow {
        ts,
        translation,
        rotation: mat3::rotation_from_quat(&[qw, qx, qy, qz]),
        quaternion_xyzw,
        frame_id,
        child_frame_id,
    }
}

/// One `nav_msgs/Odometry` or `geometry_msgs/PoseStamped` payload at `ts`, if it decodes as either.
pub(crate) fn odometry_row(ts: f64, data: &[u8]) -> Option<OdomRow> {
    if let Ok(message) = Odometry::decode(data) {
        return Some(odom_from_odometry(ts, &message));
    }
    if let Ok(message) = PoseStamped::decode(data) {
        return Some(odom_from_pose_stamped(ts, &message));
    }
    None
}

/// Read an odometry stream of `nav_msgs/Odometry` or `geometry_msgs/PoseStamped` (legacy go2) payloads.
pub fn read_odometry(connection: &Connection, stream: &str) -> Result<Vec<OdomRow>, String> {
    let rows = read_stream(connection, stream, odometry_row)?;
    if rows.is_empty() {
        return Err(format!(
            "odom stream {stream:?} decoded no Odometry/PoseStamped rows"
        ));
    }
    Ok(rows)
}

/// Call `visit` with each PointCloud2 scan of a lidar stream in time order, one at a time, for its first `until_s` seconds.
pub fn for_each_scan(
    connection: &Connection,
    stream: &str,
    until_s: f64,
    mut visit: impl FnMut(ScanRow) -> Result<(), String>,
) -> Result<(), String> {
    for_each_row(connection, stream, until_s, |ts, data| {
        let Ok(message) = PointCloud2::decode(data) else {
            return Ok(());
        };
        let Ok(points) = extract_xyz(&message) else {
            return Ok(());
        };
        visit(ScanRow {
            ts,
            points,
            frame_id: message.header.frame_id.clone(),
        })
    })
}

/// A rigid transform taking points in `child` to `parent` (tf's parent->child edge): p_parent = rotation * p_child + translation.
#[derive(Clone, Copy, Debug)]
pub struct Rigid {
    pub rotation: Mat3,
    pub translation: Vec3,
}

/// Float noise allowed when deciding a mount is the identity transform.
const IDENTITY_TOLERANCE: f64 = 1e-12;
/// Float noise allowed between repeats of a tf edge that still counts as a static mount.
const STATIC_EDGE_TOLERANCE: f64 = 1e-9;

impl Rigid {
    pub fn identity() -> Rigid {
        Rigid {
            rotation: mat3::identity(),
            translation: [0.0; 3],
        }
    }

    /// self * other: apply `other`, then `self`.
    pub fn compose(&self, other: &Rigid) -> Rigid {
        Rigid {
            rotation: mat3::mat_mul(&self.rotation, &other.rotation),
            translation: mat3::add(
                &mat3::mat_vec(&self.rotation, &other.translation),
                &self.translation,
            ),
        }
    }

    pub fn inverse(&self) -> Rigid {
        let rotation = mat3::transpose(&self.rotation);
        let back = mat3::mat_vec(&rotation, &self.translation);
        Rigid {
            rotation,
            translation: [-back[0], -back[1], -back[2]],
        }
    }

    pub fn is_identity(&self) -> bool {
        let rotation = &self.rotation;
        let identity = mat3::identity();
        (0..3).all(|row| {
            (0..3).all(|column| {
                (rotation[row][column] - identity[row][column]).abs() < IDENTITY_TOLERANCE
            })
        }) && mat3::norm(&self.translation) < IDENTITY_TOLERANCE
    }
}

/// One tf edge: its first value, and whether every later message repeated it (a static mount; moving edges are never looked up).
struct TfEdge {
    parent: String,
    child: String,
    transform: Rigid,
    constant: bool,
}

/// The recording's tf tree (the `tf` stream of TFMessages), for looking up its fixed mounts.
pub struct TfTree {
    edges: Vec<TfEdge>,
}

impl TfTree {
    /// Read every transform of the `tf` stream; a recording without one has an empty tree.
    pub fn read(connection: &Connection) -> Result<TfTree, String> {
        let has_tf: bool = connection
            .query_row(
                "SELECT EXISTS(SELECT 1 FROM sqlite_master WHERE type='table' AND name='tf')",
                [],
                |row| row.get(0),
            )
            .map_err(|error| error.to_string())?;
        let mut tree = TfTree { edges: Vec::new() };
        if has_tf {
            for_each_row(connection, "tf", f64::INFINITY, |_, data| {
                tree.add_message(data);
                Ok(())
            })?;
        }
        Ok(tree)
    }

    /// An empty tree, for recordings read another way (each TFMessage given to `add_message`).
    pub fn empty() -> TfTree {
        TfTree { edges: Vec::new() }
    }

    /// Adds a TFMessage payload's transforms (one that doesn't decode is skipped).
    pub fn add_message(&mut self, data: &[u8]) {
        let Ok(message) = TFMessage::decode(data) else {
            return;
        };
        for stamped in &message.transforms {
            let translation = &stamped.transform.translation;
            let quaternion = &stamped.transform.rotation;
            let transform = Rigid {
                rotation: mat3::mat_from_quat(&[
                    quaternion.w,
                    quaternion.x,
                    quaternion.y,
                    quaternion.z,
                ]),
                translation: [translation.x, translation.y, translation.z],
            };
            let (parent, child) = (&stamped.header.frame_id, &stamped.child_frame_id);
            match self
                .edges
                .iter_mut()
                .find(|edge| edge.parent == *parent && edge.child == *child)
            {
                Some(edge) => {
                    let same = (0..3).all(|row| {
                        (edge.transform.translation[row] - transform.translation[row]).abs()
                            < STATIC_EDGE_TOLERANCE
                            && (0..3).all(|column| {
                                (edge.transform.rotation[row][column]
                                    - transform.rotation[row][column])
                                    .abs()
                                    < STATIC_EDGE_TOLERANCE
                            })
                    });
                    edge.constant &= same;
                }
                None => self.edges.push(TfEdge {
                    parent: parent.clone(),
                    child: child.clone(),
                    transform,
                    constant: true,
                }),
            }
        }
    }

    /// The fixed transform taking points in `source` to `target` through constant edges (walked either way); Err if none.
    pub fn lookup(&self, target: &str, source: &str) -> Result<Rigid, String> {
        if target == source {
            return Ok(Rigid::identity());
        }
        // breadth-first from `source`, each reached frame holding source -> that frame
        let mut reached: Vec<(String, Rigid)> = vec![(source.to_string(), Rigid::identity())];
        let mut next = 0;
        while next < reached.len() {
            let (frame, to_frame) = reached[next].clone();
            next += 1;
            for edge in self.edges.iter().filter(|edge| edge.constant) {
                let (neighbour, step) = if edge.child == frame {
                    (&edge.parent, edge.transform)
                } else if edge.parent == frame {
                    (&edge.child, edge.transform.inverse())
                } else {
                    continue;
                };
                if reached
                    .iter()
                    .any(|(reached_frame, _)| reached_frame == neighbour)
                {
                    continue;
                }
                let to_neighbour = step.compose(&to_frame);
                if neighbour == target {
                    return Ok(to_neighbour);
                }
                reached.push((neighbour.clone(), to_neighbour));
            }
        }
        let moving: Vec<String> = self
            .edges
            .iter()
            .filter(|edge| !edge.constant)
            .map(|edge| format!("{}->{}", edge.parent, edge.child))
            .collect();
        Err(format!(
            "the recording's tf has no fixed transform from {source:?} to {target:?} \
             (its static edges: {:?}; moving edges, not used: {moving:?})",
            self.edges
                .iter()
                .filter(|edge| edge.constant)
                .map(|edge| format!("{}->{}", edge.parent, edge.child))
                .collect::<Vec<_>>()
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quote_ident_doubles_quotes_and_refuses_nul() {
        assert_eq!(quote_ident(r#"a"b/c"#).unwrap(), r#""a""b/c""#);
        assert_eq!(
            quote_ident("foo\0bar").unwrap_err(),
            r#"table name "foo\0bar" contains a NUL byte"#
        );
    }

    fn edge(
        parent: &str,
        child: &str,
        rotation: Mat3,
        translation: Vec3,
        constant: bool,
    ) -> TfEdge {
        TfEdge {
            parent: parent.into(),
            child: child.into(),
            transform: Rigid {
                rotation,
                translation,
            },
            constant,
        }
    }

    #[test]
    fn lookup_chains_static_edges_either_way_and_skips_moving_ones() {
        let half: f64 = -0.384; // the Mid-360's ~44 degree pitch
        let pitch = mat3::mat_from_quat(&[half.cos(), 0.0, half.sin(), 0.0]);
        let tree = TfTree {
            edges: vec![
                edge("mid360_link", "base_link", pitch, [-0.1, 0.0, -0.3], true),
                edge(
                    "base_link",
                    "l1_link",
                    mat3::identity(),
                    [0.2, 0.0, 0.0],
                    true,
                ),
                edge("odom", "mid360_link", mat3::identity(), [0.0; 3], false),
            ],
        };
        // base_link's pose in mid360_link is the edge itself
        let up = tree.lookup("mid360_link", "base_link").unwrap();
        assert!(mat3::norm(&mat3::sub(&up.translation, &[-0.1, 0.0, -0.3])) < 1e-12);
        // points in mid360_link -> l1_link walks two edges backwards: undoing both returns the point
        let down = tree.lookup("l1_link", "mid360_link").unwrap();
        let back = tree.lookup("mid360_link", "l1_link").unwrap();
        let round_trip = down.compose(&back);
        assert!(mat3::norm(&round_trip.translation) < 1e-12);
        assert!(mat3::angular_distance(&round_trip.rotation, &mat3::identity()) < 1e-9);
        let point = [1.0, 2.0, 3.0];
        let via_base = mat3::sub(
            &mat3::mat_vec(
                &mat3::transpose(&pitch),
                &mat3::sub(&point, &[-0.1, 0.0, -0.3]),
            ),
            &[0.2, 0.0, 0.0],
        );
        let direct = mat3::add(&mat3::mat_vec(&down.rotation, &point), &down.translation);
        assert!(mat3::norm(&mat3::sub(&via_base, &direct)) < 1e-12);
        assert!(tree.lookup("odom", "base_link").is_err());
    }
}

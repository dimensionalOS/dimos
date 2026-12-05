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

//! Reads a premap from a memory2 .db the Map Editor's "GSC premap" step wrote (streams `map_<name>_<leaf>`, see its schema).

use std::sync::Arc;

use lcm_msgs::nav_msgs::Odometry;
use lcm_msgs::sensor_msgs::PointCloud2;
use rusqlite::Connection;

use crate::closure_check::alignment_memo::target_from_world;
use crate::location_constraint::LocationConstraint;
use crate::mat3::{self, Mat3};
use crate::offline::memory2::{read_odometry, read_stream, Rigid, TfTree};
use crate::pointcloud::transform_cloud;
use crate::relocalization::premap::{Premap, PremapKeyframe, PremapLandmark, PremapScanContext};
use crate::solve::{Edge, Noise};

/// Premap `name` from the .db at `path`, moved into `body_frame` by the file's static tf; `landmark_id` numbers its landmarks as live ones.
pub fn load_premap(
    path: &std::path::Path,
    name: &str,
    body_frame: &str,
    landmark_id: &mut dyn FnMut(&str) -> u64,
) -> Result<Premap, String> {
    let connection = open_premap_db(path)?;
    let stream = |leaf: &str| format!("map_{}_{leaf}", name.replace('/', "_"));
    let missing: Vec<String> = REQUIRED_STREAMS
        .iter()
        .map(|leaf| stream(leaf))
        .filter(|table| !stream_exists(&connection, table).unwrap_or(false))
        .collect();
    if !missing.is_empty() {
        let maps = premap_names(&connection);
        let found = if maps.is_empty() {
            "it has no GSC premap".to_string()
        } else {
            format!("its GSC premaps are named {maps:?} (set premap_name)")
        };
        return Err(format!(
            "{path:?} has no GSC premap {name:?} (missing {missing:?}); {found}. {HOW_TO_BUILD}"
        ));
    }
    let poses = read_odometry(&connection, &stream("keyframe_poses"))?;
    // each keyframe's cloud, in the frame its tags name (`frame`), keyed by the keyframe index in its frame_id
    let clouds = read_stream(&connection, &stream("keyframes"), |ts, data| {
        let message = PointCloud2::decode(data).ok()?;
        let index = keyframe_index(&message.header.frame_id)?;
        let points = crate::publish::extract_xyz(&message).ok()?;
        Some((index, ts, points))
    })?;
    let frame = read_keyframe_frame(&connection, &stream("keyframes"))?;
    // the Map Editor poses keyframes in the odometry's child frame; GSC's body frame may sit at a static mount from it
    let body_in_frame = if frame.is_empty() || frame == body_frame {
        Rigid::identity()
    } else {
        TfTree::read(&connection)?
            .lookup(&frame, body_frame)
            .map_err(|e| format!("premap keyframe frame {frame:?} -> {body_frame}: {e}"))?
    };
    let frame_in_body = body_in_frame.inverse();
    let mut keyframes: Vec<PremapKeyframe> = poses
        .iter()
        .map(|row| {
            let pose = Rigid {
                rotation: row.rotation,
                translation: row.translation,
            }
            .compose(&body_in_frame);
            PremapKeyframe {
                time: row.ts,
                rotation: pose.rotation,
                position: pose.translation,
                cloud: None,
                odometry: None,
            }
        })
        .collect();
    // each keyframe's odometry pose (older premaps have none), moved to the body frame as the solved ones
    if let Ok(odometry) = read_odometry(&connection, &stream("keyframe_odometry")) {
        if odometry.len() == keyframes.len() {
            for (keyframe, row) in keyframes.iter_mut().zip(&odometry) {
                let pose = Rigid {
                    rotation: row.rotation,
                    translation: row.translation,
                }
                .compose(&body_in_frame);
                keyframe.odometry = Some((pose.rotation, pose.translation));
            }
        }
    }
    for (index, _, points) in clouds {
        if let Some(keyframe) = keyframes.get_mut(index) {
            keyframe.cloud = Some(Arc::new(transform_cloud(
                &points,
                &frame_in_body.rotation,
                &frame_in_body.translation,
            )));
        }
    }
    let edges = |leaf: &str| -> Result<Vec<Edge>, String> {
        read_stream(&connection, &stream(leaf), |_, data| {
            let message = Odometry::decode(data).ok()?;
            let from = keyframe_index(&message.header.frame_id)?;
            let to = keyframe_index(&message.child_frame_id)?;
            edge_in_body(from, to, &message, &body_in_frame)
        })
    };
    let odometry_edges = edges("odometry_edges")?;
    // the Map Editor leaves an empty stream out of a .db: a premap whose single pass closed no loop has no loop_edges table
    let loop_edges = if stream_exists(&connection, &stream("loop_edges"))? {
        edges("loop_edges")?
    } else {
        Vec::new()
    };
    let landmarks = read_stream(&connection, &stream("landmarks"), |_, data| {
        let constraint = LocationConstraint::decode(data).ok()?;
        let covariance: Mat3 = std::array::from_fn(|i| {
            std::array::from_fn(|j| constraint.covariance[(3 + i) * 6 + 3 + j])
        });
        Some(PremapLandmark {
            id: landmark_id(&constraint.to_id),
            time: constraint.ts,
            position: constraint.position,
            covariance,
        })
    })
    .unwrap_or_default();
    let scan_context = read_stream(&connection, &stream("scan_context"), |_, data| {
        let message = lcm_msgs::std_msgs::String::decode(data).ok()?;
        let json: serde_json::Value = serde_json::from_str(&message.data).ok()?;
        Some(PremapScanContext {
            num_rings: json["rings"].as_i64()? as i32,
            num_sectors: json["sectors"].as_i64()? as i32,
            max_range_m: json["max_range_m"].as_f64()?,
            lidar_height_m: json["lidar_height_m"].as_f64()?,
            top_k: json["top_k"].as_i64()? as i32,
            match_threshold: json["match_threshold"].as_f64()?,
        })
    })
    .ok()
    .and_then(|settings| settings.into_iter().next());
    if keyframes.is_empty() {
        return Err(format!("{path:?} has no premap {name:?} keyframes"));
    }
    Ok(Premap {
        name: name.to_string(),
        keyframes,
        odometry_edges,
        loop_edges,
        landmarks,
        scan_context,
    })
}

/// The streams (after `map_<name>_`) a premap can't load without.
const REQUIRED_STREAMS: [&str; 3] = ["keyframe_poses", "keyframes", "odometry_edges"];

const HOW_TO_BUILD: &str = "Build a premap with the Map Editor (dimOS Desktop, v0.3.12 or newer): open the run's \
.db recording, click Generate, open Details, tick \"GSC premap (to relocalize on)\" (it needs the corrected tf step \
too) and run it; the map's name there is premap_name, and that .db is the premap file";

/// The premap .db at `path` opened read-only, or why it is not one.
fn open_premap_db(path: &std::path::Path) -> Result<Connection, String> {
    let mut header = Vec::new();
    std::fs::File::open(path)
        .and_then(|file| {
            std::io::Read::read_to_end(&mut std::io::Read::take(file, 16), &mut header)
        })
        .map_err(|e| format!("premap {path:?}: {e}. {HOW_TO_BUILD}"))?;
    if header != b"SQLite format 3\0" {
        let mcap = header.starts_with(b"\x89MCAP");
        let what = if mcap {
            "an .mcap; GSC reads a premap only from a memory2 .db (the Map Editor writes it into either)"
        } else {
            "not a memory2 .db"
        };
        return Err(format!("premap {path:?} is {what}. {HOW_TO_BUILD}"));
    }
    Connection::open_with_flags(path, rusqlite::OpenFlags::SQLITE_OPEN_READ_ONLY)
        .map_err(|e| format!("open {path:?}: {e}"))
}

/// The names of the premaps a .db holds (each `map_<name>_keyframe_poses` table).
fn premap_names(connection: &Connection) -> Vec<String> {
    let names = || -> rusqlite::Result<Vec<String>> {
        let mut statement = connection.prepare(
            "SELECT name FROM sqlite_master WHERE type = 'table' AND name LIKE 'map\\_%\\_keyframe\\_poses' ESCAPE '\\'",
        )?;
        let rows = statement.query_map([], |row| row.get::<_, String>(0))?;
        rows.collect()
    };
    names()
        .unwrap_or_default()
        .iter()
        .filter_map(|table| {
            Some(
                table
                    .strip_prefix("map_")?
                    .strip_suffix("_keyframe_poses")?
                    .to_string(),
            )
        })
        .collect()
}

/// Whether the .db has a table named `stream`.
fn stream_exists(connection: &Connection, stream: &str) -> Result<bool, String> {
    connection
        .query_row(
            "SELECT count(*) FROM sqlite_master WHERE type = 'table' AND name = ?1",
            [stream],
            |row| row.get::<_, i64>(0),
        )
        .map(|n| n > 0)
        .map_err(|e| format!("{stream}: {e}"))
}

/// `keyframe/<i>` -> i.
fn keyframe_index(frame_id: &str) -> Option<usize> {
    frame_id.strip_prefix("keyframe/")?.parse().ok()
}

/// The frame the keyframes' clouds and poses are in: the `frame` tag of the keyframes stream's rows ("" if untagged).
fn read_keyframe_frame(connection: &Connection, stream: &str) -> Result<String, String> {
    let sql = format!(
        "SELECT json_extract(tags, '$.frame') FROM \"{}\" LIMIT 1",
        stream.replace('"', "")
    );
    connection
        .query_row(&sql, [], |row| row.get::<_, Option<String>>(0))
        .map(|frame| frame.unwrap_or_default())
        .map_err(|e| format!("{stream}: {e}"))
}

/// An edge `from -> to` (pose of `to` in `from`, ROS covariance x y z rx ry rz) between body frames `M` from the sensor frame.
fn edge_in_body(from: usize, to: usize, message: &Odometry, body_in_frame: &Rigid) -> Option<Edge> {
    let pose = &message.pose.pose;
    let measured = Rigid {
        rotation: mat3::rotation_from_quat(&[
            pose.orientation.w,
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
        ]),
        translation: [pose.position.x, pose.position.y, pose.position.z],
    };
    let in_body = body_in_frame
        .inverse()
        .compose(&measured)
        .compose(body_in_frame);
    // ROS order (translation, rotation) to the edge's (rotation, translation)
    let ros = &message.pose.covariance;
    let swap = |i: usize| (i + 3) % 6;
    let covariance = std::array::from_fn(|i| std::array::from_fn(|j| ros[swap(i) * 6 + swap(j)]));
    // a perturbation of the sensor-frame step seen in the body frame (the mount's adjoint)
    let noise = Noise::from_covariance(&covariance)?.transformed(&target_from_world((
        &body_in_frame.rotation,
        &body_in_frame.translation,
    )))?;
    Some(Edge::correlated(
        from,
        to,
        in_body.rotation,
        in_body.translation,
        noise,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn error_for(file_name: &str, write: impl FnOnce(&std::path::Path)) -> String {
        let path =
            std::env::temp_dir().join(format!("gsc_premap_{}_{file_name}", std::process::id()));
        let _ = std::fs::remove_file(&path);
        write(&path);
        let error = load_premap(&path, "v1", "base_link", &mut |_| 0)
            .err()
            .expect("an error");
        let _ = std::fs::remove_file(&path);
        error
    }

    #[test]
    fn an_mcap_premap_says_to_use_a_db_built_by_the_map_editor() {
        let error = error_for("a.mcap", |path| {
            std::fs::write(path, b"\x89MCAP0\r\n").unwrap()
        });
        assert!(
            error.contains("is an .mcap") && error.contains("Map Editor"),
            "{error}"
        );
    }

    #[test]
    fn a_db_without_the_premap_names_the_missing_streams_and_the_premaps_it_has() {
        let error = error_for("b.db", |path| {
            let connection = Connection::open(path).unwrap();
            connection
                .execute_batch("CREATE TABLE map_office_keyframe_poses (id INTEGER); CREATE TABLE map_v1_keyframes (id INTEGER);")
                .unwrap();
        });
        assert!(
            error.contains("map_v1_keyframe_poses") && !error.contains("\"map_v1_keyframes\""),
            "{error}"
        );
        assert!(
            error.contains("[\"office\"]") && error.contains("GSC premap (to relocalize on)"),
            "{error}"
        );
    }
}

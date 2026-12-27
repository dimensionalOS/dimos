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

//! Reads a premap from the .db or .mcap the Map Editor's "GSC premap" step wrote (see its schema).

use std::sync::Arc;

use dimos_module::lcm_msgs::nav_msgs::Odometry;
use dimos_module::lcm_msgs::sensor_msgs::PointCloud2;
use dimos_module::lcm_msgs::visualization_msgs::InteractiveMarkerUpdate;

use crate::closure_check::alignment_memo::target_from_world;
use crate::location_constraint::LocationConstraint;
use crate::mat3::{self, Mat3};
use crate::offline::memory2::{odometry_row, Rigid};
use crate::pointcloud::transform_cloud;
use crate::relocalization::calibration::Calibration;
use crate::relocalization::premap::{Premap, PremapKeyframe, PremapLandmark, PremapScanContext};
use crate::relocalization::premap_file::PremapFile;
use crate::solve::{Edge, Noise};

/// A named location's landmark id: the prefix, then its name.
pub const NAMED_LOCATION_PREFIX: &str = "named/";

/// Premap `name` from the .db or .mcap at `path`, moved into `body_frame` by the file's static tf; `landmark_id` numbers its landmarks as live ones.
pub fn load_premap(
    path: &std::path::Path,
    name: &str,
    body_frame: &str,
    landmark_id: &mut dyn FnMut(&str) -> u64,
) -> Result<Premap, String> {
    let file = PremapFile::open(path).map_err(|e| format!("premap {e}. {HOW_TO_BUILD}"))?;
    let stream = |leaf: &str| file.stream(name, leaf);
    let missing: Vec<String> = REQUIRED_STREAMS
        .iter()
        .map(|leaf| stream(leaf))
        .filter(|table| !file.has(table))
        .collect();
    if !missing.is_empty() {
        let maps = file.premap_names();
        let found = if maps.is_empty() {
            "it has no GSC premap".to_string()
        } else {
            format!("its GSC premaps are named {maps:?} (set premap_name)")
        };
        return Err(format!(
            "{path:?} has no GSC premap {name:?} (missing {missing:?}); {found}. {HOW_TO_BUILD}"
        ));
    }
    let poses = file.read(&stream("keyframe_poses"), odometry_row)?;
    // each keyframe's cloud, in the frame its tags name (`frame`), keyed by the keyframe index in its frame_id
    let clouds = file.read(&stream("keyframes"), |ts, data| {
        let message = PointCloud2::decode(data).ok()?;
        let index = keyframe_index(&message.header.frame_id)?;
        let points = crate::publish::extract_xyz(&message).ok()?;
        Some((index, ts, points))
    })?;
    let frame = file.keyframe_frame(&stream("keyframes"))?;
    // the Map Editor poses keyframes in the odometry's child frame; GSC's body frame may sit at a static mount from it
    let body_in_frame = if frame.is_empty() || frame == body_frame {
        Rigid::identity()
    } else {
        file.tf()?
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
    if let Ok(odometry) = file.read(&stream("keyframe_odometry"), odometry_row) {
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
        file.read(&stream(leaf), |_, data| {
            let message = Odometry::decode(data).ok()?;
            let from = keyframe_index(&message.header.frame_id)?;
            let to = keyframe_index(&message.child_frame_id)?;
            edge_in_body(from, to, &message, &body_in_frame)
        })
    };
    let odometry_edges = edges("odometry_edges")?;
    // the Map Editor leaves an empty stream out of a .db: a premap whose single pass closed no loop has no loop_edges table
    let loop_edges = if file.has(&stream("loop_edges")) {
        edges("loop_edges")?
    } else {
        Vec::new()
    };
    // a landmark that does not decode fails the load (an old premap must be saved again), rather than quietly dropping it
    let mut landmark_error = None;
    let landmarks = file
        .read(&stream("landmarks"), |_, data| {
            let constraint = match LocationConstraint::decode(data) {
                Ok(constraint) => constraint,
                Err(e) => {
                    landmark_error.get_or_insert(e.to_string());
                    return None;
                }
            };
            let covariance: Mat3 = std::array::from_fn(|i| {
                std::array::from_fn(|j| constraint.covariance[(3 + i) * 6 + 3 + j])
            });
            Some(PremapLandmark {
                id: landmark_id(&constraint.to_id),
                time: constraint.ts,
                position: constraint.position,
                covariance,
                named: None,
            })
        })
        .unwrap_or_default();
    if let Some(e) = landmark_error {
        return Err(format!("premap landmarks: {e}"));
    }
    // the Map Editor's named locations (its newest list), each a landmark on its nearest keyframe, bent with the map
    let named = file
        .read(&stream("named_locations"), |_, data| {
            InteractiveMarkerUpdate::decode(data).ok()
        })
        .ok()
        .and_then(|lists| lists.into_iter().last())
        .map(|list| {
            list.poses
                .iter()
                .map(|named| {
                    let (p, q) = (&named.pose.position, &named.pose.orientation);
                    PremapLandmark {
                        id: landmark_id(&format!("{NAMED_LOCATION_PREFIX}{}", named.name)),
                        time: f64::NAN,
                        position: [p.x, p.y, p.z],
                        covariance: [[0.0; 3]; 3],
                        // a location saved without a heading carries a zero quaternion: no turn
                        named: Some((
                            named.name.clone(),
                            if q.w == 0.0 && q.x == 0.0 && q.y == 0.0 && q.z == 0.0 {
                                mat3::identity()
                            } else {
                                mat3::rotation_from_quat(&[q.w, q.x, q.y, q.z])
                            },
                        )),
                    }
                })
                .collect::<Vec<_>>()
        })
        .unwrap_or_default();
    let landmarks: Vec<PremapLandmark> = landmarks.into_iter().chain(named).collect();
    let scan_context = file
        .read(&stream("scan_context"), |_, data| {
            let message = dimos_module::lcm_msgs::std_msgs::String::decode(data).ok()?;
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
    // the premap's ranked fit costs; a run refuses a premap without them (`GscPgo::load_premap`)
    let calibration = file
        .read(&stream("calibration"), |_, data| {
            let message = dimos_module::lcm_msgs::std_msgs::String::decode(data).ok()?;
            calibration_from_json(&message.data)
        })
        .ok()
        .and_then(|found| found.into_iter().last());
    Ok(Premap {
        name: name.to_string(),
        keyframes,
        odometry_edges,
        loop_edges,
        landmarks,
        scan_context,
        calibration,
    })
}

/// The `calibration` stream's JSON (`Calibration::to_json`).
pub fn calibration_from_json(text: &str) -> Option<Calibration> {
    let json: serde_json::Value = serde_json::from_str(text).ok()?;
    let list = |key: &str| -> Option<Vec<f64>> {
        json[key].as_array()?.iter().map(|v| v.as_f64()).collect()
    };
    Some(Calibration {
        sigma: json["sigma"].as_f64()?,
        right: list("right")?,
        wrong: list("wrong")?,
        submap_resolution: json["submap_resolution"].as_f64()?,
        samples: json["samples"].as_u64()? as usize,
        half_range: json["half_range"].as_u64()? as usize,
        inlier_probability: json["inlier_probability"].as_f64()?,
    })
}

/// The streams (after `map_<name>_`) a premap can't load without.
const REQUIRED_STREAMS: [&str; 3] = ["keyframe_poses", "keyframes", "odometry_edges"];

const HOW_TO_BUILD: &str = "Build a premap with the Map Editor (dimOS Desktop, v0.3.12 or newer): open the run's \
recording (.db or .mcap), click Generate, open Details, tick \"GSC premap (to relocalize on)\" (it needs the corrected \
tf step too) and run it; the map's name there is premap_name, and that recording is the premap file";

/// `keyframe/<i>` -> i.
fn keyframe_index(frame_id: &str) -> Option<usize> {
    frame_id.strip_prefix("keyframe/")?.parse().ok()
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
    use rusqlite::Connection;

    fn error_for(file_name: &str, write: impl FnOnce(&std::path::Path)) -> String {
        let path =
            std::env::temp_dir().join(format!("gsc_premap_{}_{file_name}", std::process::id()));
        let _ = std::fs::remove_file(&path);
        write(&path);
        let error = load_premap(&path, "v1", "base_link", &mut |_| 0).expect_err("an error");
        let _ = std::fs::remove_file(&path);
        error
    }

    #[test]
    fn a_file_that_is_no_recording_says_how_to_build_a_premap() {
        let error = error_for("a.txt", |path| {
            std::fs::write(path, b"not a recording").unwrap()
        });
        assert!(
            error.contains("neither a memory2 .db nor an .mcap") && error.contains("Map Editor"),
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

    /// One premap's streams (leaf, ts, payload) and its keyframes' frame: three keyframes 1 m apart, their two odometry edges.
    fn premap_streams() -> Vec<(&'static str, f64, Vec<u8>)> {
        let mut rows = Vec::new();
        for i in 0..3 {
            let ts = 10.0 + i as f64;
            let mut pose = dimos_module::lcm_msgs::geometry_msgs::PoseStamped {
                header: crate::publish::make_header("world", ts),
                ..Default::default()
            };
            pose.pose.position.x = i as f64;
            pose.pose.orientation.w = 1.0;
            rows.push(("keyframe_poses", ts, pose.encode()));
            let cloud: Vec<[f32; 3]> = (0..50).map(|k| [k as f32 * 0.1, i as f32, 0.5]).collect();
            let cloud =
                crate::publish::build_xyz_cloud(&cloud, ts as i32, 0, &format!("keyframe/{i}"));
            rows.push(("keyframes", ts, cloud.encode()));
            if i > 0 {
                let mut edge = crate::publish::build_odometry(
                    &mat3::identity(),
                    &[1.0, 0.0, 0.0],
                    ts,
                    &format!("keyframe/{}", i - 1),
                    &format!("keyframe/{i}"),
                );
                edge.pose.covariance = std::array::from_fn(|k| if k % 7 == 0 { 0.01 } else { 0.0 });
                rows.push(("odometry_edges", ts, edge.encode()));
            }
        }
        let calibration = Calibration {
            sigma: 0.05,
            right: vec![0.5, 1.0],
            wrong: vec![3.0],
            submap_resolution: 0.1,
            samples: 500,
            half_range: 5,
            inlier_probability: 0.95,
        };
        let text = dimos_module::lcm_msgs::std_msgs::String {
            data: calibration.to_json(),
        };
        rows.push(("calibration", 10.0, text.encode()));
        rows
    }

    fn write_db(path: &std::path::Path, rows: &[(&str, f64, Vec<u8>)]) {
        let connection = Connection::open(path).unwrap();
        for (leaf, ts, data) in rows {
            let table = format!("map_v1_{leaf}");
            connection
                .execute_batch(&format!(
                    "CREATE TABLE IF NOT EXISTS {table} (id INTEGER PRIMARY KEY, ts REAL, tags TEXT); \
                     CREATE TABLE IF NOT EXISTS {table}_blob (id INTEGER PRIMARY KEY, data BLOB);"
                ))
                .unwrap();
            connection
                .execute(&format!("INSERT INTO {table} (ts, tags) VALUES (?1, '{{\"frame\": \"base_link\"}}')"), [ts])
                .unwrap();
            let id = connection.last_insert_rowid();
            connection
                .execute(
                    &format!("INSERT INTO {table}_blob (id, data) VALUES (?1, ?2)"),
                    rusqlite::params![id, data],
                )
                .unwrap();
        }
    }

    /// As the Map Editor appends a re-run: an older generation of each channel first, then the newest.
    fn write_mcap(path: &std::path::Path, rows: &[(&str, f64, Vec<u8>)]) {
        let mut writer = mcap::Writer::new(std::io::BufWriter::new(
            std::fs::File::create(path).unwrap(),
        ))
        .unwrap();
        let schema = writer.add_schema("lcm", "lcm", b"").unwrap();
        let mut channels = std::collections::HashMap::new();
        for generation in ["1.000000", "2.000000"] {
            for (leaf, ts, data) in rows {
                let metadata = std::collections::BTreeMap::from([
                    (GENERATION_KEY.to_string(), generation.to_string()),
                    ("premap.frame".to_string(), "base_link".to_string()),
                ]);
                let id = *channels.entry((generation, *leaf)).or_insert_with(|| {
                    writer
                        .add_channel(schema, &format!("map/v1/{leaf}"), "lcm", &metadata)
                        .unwrap()
                });
                // the older generation is shifted, so reading it shows
                let shift = if generation == "1.000000" { 100.0 } else { 0.0 };
                let time = ((ts + shift) * 1e9) as u64;
                let header = mcap::records::MessageHeader {
                    channel_id: id,
                    sequence: 0,
                    log_time: time,
                    publish_time: time,
                };
                writer.write_to_known_channel(&header, data).unwrap();
            }
        }
        writer.finish().unwrap();
    }

    const GENERATION_KEY: &str = "map_builder_generation";

    #[test]
    fn a_premap_loads_the_same_from_a_db_and_from_an_mcap() {
        let rows = premap_streams();
        let dir = std::env::temp_dir();
        let db = dir.join(format!("gsc_premap_{}_same.db", std::process::id()));
        let mcap = dir.join(format!("gsc_premap_{}_same.mcap", std::process::id()));
        let _ = std::fs::remove_file(&db);
        write_db(&db, &rows);
        write_mcap(&mcap, &rows);
        let load =
            |path: &std::path::Path| load_premap(path, "v1", "base_link", &mut |_| 0).unwrap();
        let (from_db, from_mcap) = (load(&db), load(&mcap));
        let _ = (std::fs::remove_file(&db), std::fs::remove_file(&mcap));
        assert_eq!(from_db.keyframes.len(), 3);
        for (a, b) in from_db.keyframes.iter().zip(&from_mcap.keyframes) {
            assert_eq!(
                (a.time, a.position, a.rotation),
                (b.time, b.position, b.rotation)
            );
            assert_eq!(a.cloud.as_ref().unwrap().len(), 50);
            assert_eq!(a.cloud, b.cloud);
        }
        assert_eq!(from_db.odometry_edges.len(), 2);
        assert_eq!(
            format!("{:?}", from_db.odometry_edges),
            format!("{:?}", from_mcap.odometry_edges)
        );
    }
}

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

//! The premap's tags and their sizes, read from the file whose path `PremapModule` sends on `map_source`.

use std::collections::HashMap;

use dimos_module::lcm_msgs::vision_msgs::Detection3DArray;
use rusqlite::{Connection, OpenFlags, OptionalExtension};

/// The stream holding the tags of the one map in a `.db` with these streams, as `resolve_map` names it.
///
/// A map is a `map_<name>_cloud` stream, and its tags are in `map_<name>_fiducials`.
fn fiducials_stream(streams: &[String]) -> Result<String, String> {
    let maps: Vec<&str> = streams
        .iter()
        .filter_map(|stream| stream.strip_prefix("map_")?.strip_suffix("_cloud"))
        .filter(|name| !name.is_empty())
        .collect();
    match maps[..] {
        [name] => Ok(format!("map_{name}_fiducials")),
        [] => Err("it holds no map".to_string()),
        _ => Err(format!("it holds {} maps: {maps:?}", maps.len())),
    }
}

/// Size in meters of each tag in the premap at `path`, by the id its detections carry.
///
/// Empty when the map has no tags. The tags are the last message of the map's fiducials stream.
/// Every tag must carry its size: a map with a tag that has none is refused.
pub fn tag_sizes(path: &str) -> Result<HashMap<String, f64>, String> {
    if !path.ends_with(".db") {
        return Err(format!("{path} is not a .db premap"));
    }
    let db = Connection::open_with_flags(path, OpenFlags::SQLITE_OPEN_READ_ONLY)
        .map_err(|e| format!("cannot open {path}: {e}"))?;
    let streams = db
        .prepare("SELECT name FROM _streams")
        .and_then(|mut names| {
            names
                .query_map([], |row| row.get::<_, String>(0))?
                .collect::<Result<Vec<_>, _>>()
        })
        .map_err(|e| format!("cannot read the streams of {path}: {e}"))?;
    let stream = fiducials_stream(&streams).map_err(|e| format!("{path}: {e}"))?;
    if !streams.contains(&stream) {
        return Ok(HashMap::new());
    }
    if !stream
        .chars()
        .all(|c| c.is_ascii_alphanumeric() || c == '_')
    {
        return Err(format!("{stream:?} is not a stream name a .db can hold"));
    }
    let last: Option<Vec<u8>> = db
        .query_row(
            &format!(
                r#"SELECT b.data FROM "{stream}" AS o JOIN "{stream}_blob" AS b USING (id) ORDER BY o.ts DESC LIMIT 1"#
            ),
            [],
            |row| row.get(0),
        )
        .optional()
        .map_err(|e| format!("cannot read {stream} in {path}: {e}"))?;
    let Some(last) = last else {
        return Ok(HashMap::new());
    };
    let tags = Detection3DArray::decode(&last)
        .map_err(|e| format!("{stream} in {path} is not a tag map: {e}"))?;
    let sizeless: Vec<&str> = tags
        .detections
        .iter()
        .filter(|tag| !(tag.bbox.size.x.is_finite() && tag.bbox.size.x > 0.0))
        .map(|tag| tag.id.as_str())
        .collect();
    if !sizeless.is_empty() {
        return Err(format!("tags {sizeless:?} in {path} carry no size"));
    }
    Ok(tags
        .detections
        .into_iter()
        .map(|tag| (tag.id, tag.bbox.size.x))
        .collect())
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use dimos_module::lcm_msgs::geometry_msgs::Vector3;
    use dimos_module::lcm_msgs::vision_msgs::{BoundingBox3D, Detection3D};
    use tempfile::TempDir;

    /// Appends a tag map stamped `ts`, each tag an id and its size, to the premap at `path`.
    fn add_tag_map(path: &str, ts: f64, tags: &[(&str, f64)]) {
        let detections = tags
            .iter()
            .map(|(id, size)| Detection3D {
                id: id.to_string(),
                bbox: BoundingBox3D {
                    size: Vector3 {
                        x: *size,
                        y: *size,
                        z: 0.0,
                    },
                    ..Default::default()
                },
                ..Default::default()
            })
            .collect();
        let tag_map = Detection3DArray {
            detections,
            ..Default::default()
        };
        let db = Connection::open(path).unwrap();
        db.execute(r#"INSERT INTO "map_v1_fiducials" (ts) VALUES (?1)"#, [ts])
            .unwrap();
        db.execute(
            r#"INSERT INTO "map_v1_fiducials_blob" VALUES (?1, ?2)"#,
            rusqlite::params![db.last_insert_rowid(), tag_map.encode()],
        )
        .unwrap();
    }

    /// A premap `.db` with the tables SqliteStore makes for one map, holding `tags` as its tag map.
    pub(crate) fn premap_with(tags: &[(&str, f64)]) -> (TempDir, String) {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("premap.db").to_str().unwrap().to_string();
        Connection::open(&path)
            .unwrap()
            .execute_batch(
                r#"CREATE TABLE _streams (name TEXT PRIMARY KEY, config TEXT NOT NULL);
                   CREATE TABLE "map_v1_fiducials" (id INTEGER PRIMARY KEY AUTOINCREMENT, ts REAL NOT NULL);
                   CREATE TABLE "map_v1_fiducials_blob" (id INTEGER PRIMARY KEY, data BLOB NOT NULL);
                   INSERT INTO _streams VALUES ('map_v1_cloud', '{}'), ('map_v1_fiducials', '{}');"#,
            )
            .unwrap();
        add_tag_map(&path, 10.0, tags);
        (dir, path)
    }

    #[test]
    fn each_tag_of_the_premap_comes_with_its_own_size() {
        let (_dir, path) = premap_with(&[("tag_25", 0.5)]);
        add_tag_map(&path, 20.0, &[("tag_25", 0.1), ("dock", 0.16)]);
        assert_eq!(
            tag_sizes(&path).unwrap(),
            HashMap::from([("tag_25".into(), 0.1), ("dock".into(), 0.16)])
        );

        // a newer tag map with a tag that carries no size
        add_tag_map(&path, 30.0, &[("tag_25", 0.1), ("tag_9", 0.0)]);
        assert!(tag_sizes(&path).unwrap_err().contains("tag_9"));
    }
}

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

//! Reads a premap from a .db (streams `map_<name>_<leaf>`) or an .mcap (LCM channels `map/<name>/<leaf>`).

use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;

use mcap::sans_io::indexed_reader::{IndexedReadEvent, IndexedReader, IndexedReaderOptions};
use mcap::{Channel, Summary};
use rusqlite::Connection;

use crate::offline::memory2::{quote_ident, read_stream, TfTree};

/// The Map Editor's channel metadata: when a generation step wrote the channel (a re-run appends a newer one).
const GENERATION_KEY: &str = "map_builder_generation";
/// The first bytes of every SQLite file.
const SQLITE_MAGIC: &[u8] = b"SQLite format 3\0";

pub enum PremapFile {
    Db(Connection),
    Mcap {
        file: memmap2::Mmap,
        summary: Summary,
        /// each topic's channel to read: its newest Map Editor generation, else the recorded one
        channels: HashMap<String, Arc<Channel<'static>>>,
    },
}

impl PremapFile {
    /// The .db or .mcap at `path` (told apart by its first bytes), or why it is neither.
    pub fn open(path: &Path) -> Result<PremapFile, String> {
        let mut header = Vec::new();
        std::fs::File::open(path)
            .and_then(|file| {
                std::io::Read::read_to_end(
                    &mut std::io::Read::take(file, SQLITE_MAGIC.len() as u64),
                    &mut header,
                )
            })
            .map_err(|error| format!("open {path:?}: {error}"))?;
        if header == SQLITE_MAGIC {
            let connection =
                Connection::open_with_flags(path, rusqlite::OpenFlags::SQLITE_OPEN_READ_ONLY)
                    .map_err(|error| format!("open {path:?}: {error}"))?;
            return Ok(PremapFile::Db(connection));
        }
        if !header.starts_with(b"\x89MCAP") {
            return Err(format!("{path:?} is neither a memory2 .db nor an .mcap"));
        }
        let file = std::fs::File::open(path).map_err(|error| format!("open {path:?}: {error}"))?;
        // SAFETY: read-only map of a recording nothing writes while GSC starts
        let file = unsafe { memmap2::Mmap::map(&file) }
            .map_err(|error| format!("map {path:?}: {error}"))?;
        let summary = Summary::read(&file)
            .map_err(|error| format!("{path:?}: {error}"))?
            .ok_or_else(|| format!("{path:?} has no summary (an unfinished .mcap)"))?;
        let mut channels: HashMap<String, Arc<Channel<'static>>> = HashMap::new();
        for channel in summary.channels.values() {
            let generation = |channel: &Channel| {
                channel
                    .metadata
                    .get(GENERATION_KEY)
                    .and_then(|text| text.parse::<f64>().ok())
            };
            let newer = match channels.get(&channel.topic) {
                Some(kept) => {
                    generation(channel).unwrap_or(f64::NEG_INFINITY)
                        > generation(kept).unwrap_or(f64::NEG_INFINITY)
                }
                None => true,
            };
            if newer {
                channels.insert(channel.topic.clone(), Arc::clone(channel));
            }
        }
        Ok(PremapFile::Mcap {
            file,
            summary,
            channels,
        })
    }

    /// Map `name`'s stream `leaf` as this file names it.
    pub fn stream(&self, name: &str, leaf: &str) -> String {
        match self {
            PremapFile::Db(_) => format!("map_{}_{leaf}", name.replace('/', "_")),
            PremapFile::Mcap { .. } => format!("map/{name}/{leaf}"),
        }
    }

    /// Whether the file has `stream` with at least one message.
    pub fn has(&self, stream: &str) -> bool {
        match self {
            PremapFile::Db(connection) => connection
                .query_row(
                    "SELECT count(*) FROM sqlite_master WHERE type = 'table' AND name = ?1",
                    [stream],
                    |row| row.get::<_, i64>(0),
                )
                .is_ok_and(|count| count > 0),
            PremapFile::Mcap {
                summary, channels, ..
            } => channels.get(stream).is_some_and(|channel| {
                summary
                    .stats
                    .as_ref()
                    .and_then(|stats| stats.channel_message_counts.get(&channel.id))
                    .is_none_or(|&count| count > 0)
            }),
        }
    }

    /// Every message of `stream` in time order that `decode` (ts in seconds, payload) keeps.
    pub fn read<T>(
        &self,
        stream: &str,
        mut decode: impl FnMut(f64, &[u8]) -> Option<T>,
    ) -> Result<Vec<T>, String> {
        match self {
            PremapFile::Db(connection) => read_stream(connection, stream, decode),
            PremapFile::Mcap { channels, .. } => {
                let Some(channel) = channels.get(stream) else {
                    return Err(format!("no channel {stream:?}"));
                };
                let mut out = Vec::new();
                self.each_message(&[channel.id], |_, ts, data| {
                    if let Some(value) = decode(ts, data) {
                        out.push(value);
                    }
                })?;
                Ok(out)
            }
        }
    }

    /// The frame the keyframes are posed in ("" if unnamed): a .db row's `frame` tag, an .mcap channel's `premap.frame`.
    pub fn keyframe_frame(&self, keyframes: &str) -> Result<String, String> {
        match self {
            PremapFile::Db(connection) => {
                let sql = format!(
                    "SELECT json_extract(tags, '$.frame') FROM {} LIMIT 1",
                    quote_ident(keyframes)?
                );
                connection
                    .query_row(&sql, [], |row| row.get::<_, Option<String>>(0))
                    .map(|frame| frame.unwrap_or_default())
                    .map_err(|error| format!("{keyframes}: {error}"))
            }
            PremapFile::Mcap { channels, .. } => Ok(channels
                .get(keyframes)
                .and_then(|channel| channel.metadata.get("premap.frame").cloned())
                .unwrap_or_default()),
        }
    }

    /// The recording's tf tree: a .db's `tf` stream, an .mcap's LCM tf channels (`tf`, `/tf_static`, `dimos/tf/tf2_msgs.TFMessage`, ...).
    pub fn tf(&self) -> Result<TfTree, String> {
        match self {
            PremapFile::Db(connection) => TfTree::read(connection),
            PremapFile::Mcap { channels, .. } => {
                let ids: Vec<u16> = channels
                    .values()
                    .filter(|channel| channel.message_encoding == "lcm")
                    .filter(|channel| matches!(stream_name(&channel.topic), "tf" | "tf_static"))
                    .map(|channel| channel.id)
                    .collect();
                let mut tree = TfTree::empty();
                if !ids.is_empty() {
                    self.each_message(&ids, |_, _, data| tree.add_message(data))?;
                }
                Ok(tree)
            }
        }
    }

    /// The names of the premaps the file holds (each with a `keyframe_poses` stream).
    pub fn premap_names(&self) -> Vec<String> {
        let mut names: Vec<String> = match self {
            PremapFile::Db(connection) => {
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
            PremapFile::Mcap { channels, .. } => channels
                .keys()
                .filter_map(|topic| {
                    Some(
                        topic
                            .strip_prefix("map/")?
                            .strip_suffix("/keyframe_poses")?
                            .to_string(),
                    )
                })
                .collect(),
        };
        names.sort();
        names
    }

    /// Visits each message of the channels `ids` in log-time order: (channel id, seconds, payload).
    fn each_message(
        &self,
        ids: &[u16],
        mut visit: impl FnMut(u16, f64, &[u8]),
    ) -> Result<(), String> {
        let PremapFile::Mcap { file, summary, .. } = self else {
            unreachable!("each_message reads an .mcap");
        };
        let topics: Vec<String> = ids
            .iter()
            .filter_map(|id| {
                summary
                    .channels
                    .get(id)
                    .map(|channel| channel.topic.clone())
            })
            .collect();
        let options = IndexedReaderOptions::new().include_topics(topics);
        let mut reader =
            IndexedReader::new_with_options(summary, options).map_err(|error| error.to_string())?;
        while let Some(event) = reader.next_event() {
            match event.map_err(|error| error.to_string())? {
                IndexedReadEvent::ReadChunkRequest { offset, length } => {
                    let start = offset as usize;
                    let chunk = file
                        .get(start..start + length)
                        .ok_or_else(|| "chunk past the end of the .mcap".to_string())?;
                    reader
                        .insert_chunk_record_data(offset, chunk)
                        .map_err(|error| error.to_string())?;
                }
                IndexedReadEvent::Message { header, data } => {
                    // a topic's older generations share its name: only the channel asked for counts
                    if ids.contains(&header.channel_id) {
                        visit(header.channel_id, header.log_time as f64 * 1e-9, data);
                    }
                }
            }
        }
        Ok(())
    }
}

/// A channel's stream name: its topic without a leading `/`, the recorder's `dimos/` prefix or a `/<pkg>.<Type>` suffix.
fn stream_name(topic: &str) -> &str {
    let name = topic.trim_start_matches('/');
    let name = name.strip_prefix("dimos/").unwrap_or(name);
    match name.rsplit_once('/') {
        Some((stream, message)) if message.contains('.') => stream,
        _ => name,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Map names come from the file's table names, so a hostile one must still read its own table and nothing else.
    #[test]
    fn hostile_map_names_read_their_own_table() {
        let path =
            std::env::temp_dir().join(format!("gsc_premap_{}_hostile.db", std::process::id()));
        // a leftover from an earlier run is replaced; only "not there" is fine
        if let Err(error) = std::fs::remove_file(&path) {
            assert_eq!(
                error.kind(),
                std::io::ErrorKind::NotFound,
                "remove {path:?}: {error}"
            );
        }
        let connection = Connection::open(&path).unwrap();
        connection
            .execute_batch("CREATE TABLE victim (x INTEGER); INSERT INTO victim VALUES (1);")
            .unwrap();
        let hostile = [
            r#"a" UNION SELECT 'injected' --"#,
            r#"b"; DROP TABLE victim; --"#,
            "c' OR 1=1 --",
            "d; DELETE FROM victim",
            "e f/g",
        ];
        for (index, name) in hostile.iter().enumerate() {
            let table =
                quote_ident(&format!("map_{}_keyframe_poses", name.replace('/', "_"))).unwrap();
            let blob_table = quote_ident(&format!(
                "map_{}_keyframe_poses_blob",
                name.replace('/', "_")
            ))
            .unwrap();
            connection
                .execute_batch(&format!(
                    "CREATE TABLE {table} (id INTEGER PRIMARY KEY, ts REAL, tags TEXT); \
                     CREATE TABLE {blob_table} (id INTEGER PRIMARY KEY, data BLOB);"
                ))
                .unwrap();
            connection
                .execute(
                    &format!(
                        "INSERT INTO {table} (ts, tags) VALUES (?1, json_object('frame', ?2))"
                    ),
                    rusqlite::params![index as f64, format!("frame_{index}")],
                )
                .unwrap();
            connection
                .execute(
                    &format!("INSERT INTO {blob_table} (id, data) VALUES (?1, ?2)"),
                    rusqlite::params![connection.last_insert_rowid(), vec![index as u8]],
                )
                .unwrap();
        }
        // a raw stream name with `/` in it (as an .mcap's channels are named) is a table name too
        connection
            .execute_batch(
                r#"CREATE TABLE "raw/odd" (id INTEGER PRIMARY KEY, ts REAL, tags TEXT);
                   CREATE TABLE "raw/odd_blob" (id INTEGER PRIMARY KEY, data BLOB);
                   INSERT INTO "raw/odd" (id, ts) VALUES (1, 9.0);
                   INSERT INTO "raw/odd_blob" (id, data) VALUES (1, x'09');"#,
            )
            .unwrap();
        drop(connection);

        let premap = PremapFile::open(&path).unwrap();
        // a .db names map `a/b`'s tables `map_a_b_...`, so the name comes back with `_` for `/`
        let names: Vec<String> = hostile.iter().map(|name| name.replace('/', "_")).collect();
        let mut expected = names.clone();
        expected.sort();
        assert_eq!(premap.premap_names(), expected);
        assert_eq!(
            premap
                .read("raw/odd", |ts, data| Some((ts, data.to_vec())))
                .unwrap(),
            vec![(9.0, vec![9])]
        );
        let refused = premap
            .read("map_x\0y_keyframe_poses", |_, _| Some(()))
            .unwrap_err();
        assert!(refused.contains("contains a NUL byte"), "{refused}");
        for (index, name) in names.iter().enumerate() {
            let stream = premap.stream(name, "keyframe_poses");
            assert!(premap.has(&stream), "{name:?}");
            assert_eq!(
                premap.keyframe_frame(&stream).unwrap(),
                format!("frame_{index}")
            );
            let rows = premap
                .read(&stream, |ts, data| Some((ts, data.to_vec())))
                .unwrap();
            assert_eq!(rows, vec![(index as f64, vec![index as u8])], "{name:?}");
        }
        drop(premap);
        let victim: i64 = Connection::open(&path)
            .unwrap()
            .query_row("SELECT count(*) FROM victim", [], |row| row.get(0))
            .unwrap();
        std::fs::remove_file(&path).unwrap();
        assert_eq!(victim, 1);
    }

    #[test]
    fn tf_channels_are_found_by_stream_name() {
        for topic in ["tf", "/tf", "dimos/tf/tf2_msgs.TFMessage"] {
            assert_eq!(stream_name(topic), "tf");
        }
        assert_eq!(stream_name("/tf_static"), "tf_static");
        assert_eq!(
            stream_name("map/office/keyframe_poses"),
            "map/office/keyframe_poses"
        );
    }
}

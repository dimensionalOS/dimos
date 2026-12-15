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

use anyhow::{Context, Result};
use rusqlite::{params, Connection};

use super::{Observation, RecordingStore};
use crate::StreamConfig;

pub struct SqliteRecordingStore {
    connection: Connection,
}

impl SqliteRecordingStore {
    pub fn open(path: &str, streams: &[StreamConfig]) -> Result<Self> {
        let connection =
            Connection::open(path).with_context(|| format!("failed to open {path}"))?;
        connection.pragma_update(None, "journal_mode", "WAL")?;
        connection.pragma_update(None, "synchronous", "NORMAL")?;
        for stream in streams {
            ensure_stream_tables(&connection, stream)?;
        }
        Ok(Self { connection })
    }
}

impl RecordingStore for SqliteRecordingStore {
    fn write_batch(&mut self, observations: &[Observation]) -> Result<()> {
        let transaction = self.connection.transaction()?;
        for observation in observations {
            insert_observation(&transaction, observation)?;
        }
        transaction.commit()?;
        Ok(())
    }

    fn finish(&mut self) -> Result<()> {
        self.connection
            .execute_batch("PRAGMA wal_checkpoint(TRUNCATE)")?;
        Ok(())
    }
}

fn ensure_stream_tables(connection: &Connection, stream: &StreamConfig) -> Result<()> {
    validate_identifier(&stream.name)?;
    let name = quote_identifier(&stream.name, "")?;
    let blob = quote_identifier(&stream.name, "_blob")?;
    let rtree = quote_identifier(&stream.name, "_rtree")?;
    connection.execute_batch(&format!(
        r#"
        CREATE TABLE IF NOT EXISTS {name} (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            ts REAL NOT NULL,
            value NUMERIC,
            pose_x REAL, pose_y REAL, pose_z REAL,
            pose_qx REAL, pose_qy REAL, pose_qz REAL, pose_qw REAL,
            tags BLOB DEFAULT (jsonb('{{}}'))
        );
        CREATE TABLE IF NOT EXISTS {blob} (
            id INTEGER PRIMARY KEY,
            data BLOB NOT NULL
        );
        CREATE VIRTUAL TABLE IF NOT EXISTS {rtree} USING rtree(
            id, x_min, x_max, y_min, y_max, z_min, z_max
        );
        "#
    ))?;
    if !stream.is_tf() {
        let index = quote_identifier(&stream.name, "_tag_reception_ts")?;
        connection.execute(
            &format!(
                "CREATE INDEX IF NOT EXISTS {index} ON {name}(json_extract(tags, '$.reception_ts'))"
            ),
            [],
        )?;
    }
    Ok(())
}

fn insert_observation(connection: &Connection, observation: &Observation) -> Result<()> {
    let name = quote_identifier(&observation.stream.name, "")?;
    if observation.stream.is_tf() {
        connection.execute(
            &format!("INSERT INTO {name} (ts) VALUES (?1)"),
            params![observation.source_ts],
        )?;
    } else {
        let tags = serde_json::json!({"reception_ts": observation.reception_ts}).to_string();
        connection.execute(
            &format!("INSERT INTO {name} (ts, tags) VALUES (?1, jsonb(?2))"),
            params![observation.source_ts, tags],
        )?;
    }
    let id = connection.last_insert_rowid();
    connection.execute(
        &format!(
            "INSERT INTO {} (id, data) VALUES (?1, ?2)",
            quote_identifier(&observation.stream.name, "_blob")?
        ),
        params![id, observation.data],
    )?;
    Ok(())
}

fn validate_identifier(name: &str) -> Result<()> {
    let mut chars = name.chars();
    let first = chars
        .next()
        .ok_or_else(|| anyhow::anyhow!("stream name is empty"))?;
    if !(first == '_' || first.is_ascii_alphabetic())
        || !chars.all(|character| character == '_' || character.is_ascii_alphanumeric())
    {
        return Err(anyhow::anyhow!("invalid stream name {name:?}"));
    }
    Ok(())
}

/// `name` + `suffix` as an SQL identifier: double-quoted, with any `"` inside doubled, so no name can end the quote.
pub(crate) fn quote_identifier(name: &str, suffix: &str) -> Result<String> {
    if name.contains('\0') || suffix.contains('\0') {
        anyhow::bail!(
            "table name {:?} contains a NUL byte",
            format!("{name}{suffix}")
        );
    }
    Ok(format!(
        "\"{}{}\"",
        name.replace('"', "\"\""),
        suffix.replace('"', "\"\"")
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Codec, StreamConfig};
    use std::sync::Arc;

    fn stream(name: &str) -> Arc<StreamConfig> {
        Arc::new(StreamConfig {
            port: name.to_string(),
            name: name.to_string(),
            payload_type: "test.Raw".to_string(),
            codec: Codec::Lcm,
            timestamp_field: None,
            json_schema: None,
        })
    }

    #[test]
    fn stream_names_cannot_inject_sql() {
        let file = tempfile::NamedTempFile::new().unwrap();
        let path = file.path().to_str().unwrap();
        let mut store = SqliteRecordingStore::open(path, &[(*stream("a")).clone()]).unwrap();
        for hostile in [
            r#"a" (ts) VALUES (7) --"#,
            r#"a"; DROP TABLE "a"; --"#,
            "a' OR 1=1 --",
            "a; DELETE FROM a",
            "a b/c",
        ] {
            let result = store.write_batch(&[Observation {
                stream: stream(hostile),
                source_ts: 1.0,
                reception_ts: 1.0,
                data: vec![1],
            }]);
            assert!(
                result.is_err(),
                "{hostile:?} has no table, so writing it must fail"
            );
        }
        let connection = Connection::open(path).unwrap();
        let rows: i64 = connection
            .query_row(r#"SELECT count(*) FROM "a""#, [], |row| row.get(0))
            .unwrap();
        assert_eq!(rows, 0, "no hostile name reached table a");
        assert!(SqliteRecordingStore::open(path, &[(*stream(r#"b"x"#)).clone()]).is_err());
    }

    #[test]
    fn quote_identifier_doubles_quotes_and_refuses_nul() {
        assert_eq!(
            quote_identifier(r#"a"b/c"#, "_blob").unwrap(),
            r#""a""b/c_blob""#
        );
        assert_eq!(
            quote_identifier("foo\0bar", "").unwrap_err().to_string(),
            r#"table name "foo\0bar" contains a NUL byte"#
        );
    }
}

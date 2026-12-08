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

//! Records what a dimos transport carried into one MCAP: each key's published bytes, unchanged.
//!
//! The file has one channel per key, created on the key's first message. Nothing is decoded,
//! so anything a query needs beyond the bytes and their times is built when the file is read.

use std::collections::hash_map::Entry;
use std::collections::{BTreeMap, HashMap};
use std::fmt;
use std::fs::File;
use std::io::{self, BufWriter};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread::{self, JoinHandle};

use mcap::records::MessageHeader;
use mcap::{Compression, McapError, WriteOptions, Writer};

mod stamp;

const CHUNK_BYTES: u64 = 8 * 1024 * 1024;
const ZSTD_LEVEL: u32 = 1;
/// The prefix dimos readers expect on a dimos topic.
const TOPIC_PREFIX: &str = "dimos/";

pub struct Options {
    /// The prefix of the run's keys, `dimos/` or `dimos-domains/<domain>/`.
    pub key_prefix: String,
}

#[derive(Debug)]
pub enum Error {
    Create(PathBuf, io::Error),
    Write(McapError),
    /// The writer thread ended early. `finish` returns why.
    WriterStopped,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Create(path, error) => write!(f, "failed to create {}: {error}", path.display()),
            Self::Write(error) => write!(f, "failed to write the recording: {error}"),
            Self::WriterStopped => write!(f, "the recording's writer has stopped"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Create(_, error) => Some(error),
            Self::Write(error) => Some(error),
            Self::WriterStopped => None,
        }
    }
}

struct Sample {
    key: String,
    payload: Vec<u8>,
    reception_ns: u64,
}

struct Channel {
    id: u16,
    sequence: u32,
    stamp: Option<stamp::StampOffset>,
}

pub struct Recorder {
    samples: Sender<Sample>,
    writer: JoinHandle<Result<(), Error>>,
}

impl Recorder {
    /// Create the file at `path` and start the thread that writes it.
    pub fn create(path: impl AsRef<Path>, options: Options) -> Result<Self, Error> {
        let path = path.as_ref();
        let file = File::create(path).map_err(|error| Error::Create(path.to_owned(), error))?;
        let writer = WriteOptions::new()
            .profile("dimos")
            .library("dimos-transport-recorder")
            .compression(Some(Compression::Zstd))
            .compression_level(ZSTD_LEVEL)
            // mcap would otherwise start one zstd worker per physical CPU.
            .compression_threads(0)
            .chunk_size(Some(CHUNK_BYTES))
            .create(BufWriter::new(file))
            .map_err(Error::Write)?;
        let (samples, received) = mpsc::channel();
        let writer = thread::Builder::new()
            .name("transport-recorder-writer".into())
            .spawn(move || write_samples(writer, &options, received))
            .expect("failed to spawn the writer thread");
        Ok(Self { samples, writer })
    }

    /// Queue one message published on `key`, received at `reception_ns` (Unix nanoseconds).
    pub fn record(&self, key: &str, payload: Vec<u8>, reception_ns: u64) -> Result<(), Error> {
        self.samples
            .send(Sample {
                key: key.to_owned(),
                payload,
                reception_ns,
            })
            .map_err(|_| Error::WriterStopped)
    }

    /// Write everything queued, then the file's index.
    pub fn finish(self) -> Result<(), Error> {
        drop(self.samples);
        self.writer.join().expect("the writer thread panicked")
    }
}

fn write_samples(
    mut writer: Writer<BufWriter<File>>,
    options: &Options,
    samples: Receiver<Sample>,
) -> Result<(), Error> {
    let mut channels: HashMap<String, Channel> = HashMap::new();
    for sample in samples {
        let channel = match channels.entry(sample.key) {
            Entry::Occupied(entry) => entry.into_mut(),
            Entry::Vacant(entry) => {
                let channel = add_channel(&mut writer, entry.key(), &options.key_prefix)?;
                entry.insert(channel)
            }
        };
        let publish_time = channel
            .stamp
            .and_then(|at| stamp::read(&sample.payload, at))
            .unwrap_or(sample.reception_ns);
        writer
            .write_to_known_channel(
                &MessageHeader {
                    channel_id: channel.id,
                    sequence: channel.sequence,
                    log_time: sample.reception_ns,
                    publish_time,
                },
                &sample.payload,
            )
            .map_err(Error::Write)?;
        channel.sequence = channel.sequence.wrapping_add(1);
    }
    writer.finish().map_err(Error::Write)?;
    Ok(())
}

fn add_channel(
    writer: &mut Writer<BufWriter<File>>,
    key: &str,
    key_prefix: &str,
) -> Result<Channel, Error> {
    let message_name = lcm_message_name(key);
    let encoding = if message_name.is_some() { "lcm" } else { "" };
    let metadata = BTreeMap::from([(
        "dimos.observation_time".to_string(),
        "publish_time".to_string(),
    )]);
    let id = writer
        .add_channel(0, &topic(key, key_prefix), encoding, &metadata)
        .map_err(Error::Write)?;
    Ok(Channel {
        id,
        sequence: 0,
        stamp: message_name.and_then(stamp::offset),
    })
}

/// The key with the run's prefix written as `dimos/`. Readers find the port and type from that.
fn topic(key: &str, key_prefix: &str) -> String {
    match key.strip_prefix(key_prefix) {
        Some(rest) => format!("{TOPIC_PREFIX}{rest}"),
        None => key.to_owned(),
    }
}

/// The LCM message name a key ends in (`sensor_msgs.Image`), if its last segment is one.
fn lcm_message_name(key: &str) -> Option<&str> {
    let (_, name) = key.rsplit_once('/')?;
    let (package, message) = name.split_once('.')?;
    let is_word = |word: &str| word.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
    let named = package.starts_with(|c: char| c.is_ascii_lowercase())
        && message.starts_with(|c: char| c.is_ascii_uppercase())
        && is_word(package)
        && is_word(message);
    named.then_some(name)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn records_each_key_on_its_own_channel() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("memory.mcap");
        let options = Options {
            key_prefix: "dimos-domains/run-1/".into(),
        };
        let recorder = Recorder::create(&path, options).unwrap();

        let image = "dimos-domains/run-1/color_image/sensor_msgs.Image";
        let odom = "dimos-domains/run-1/robot/odom/nav_msgs.Odometry";
        let untyped = "dimos-domains/run-1/agent_state";
        // An Odometry's first bytes: fingerprint, header seq, stamp seconds, stamp nanoseconds.
        let mut stamped = vec![0; 12];
        stamped.extend(1_800_000_000_i32.to_be_bytes());
        stamped.extend(5_i32.to_be_bytes());
        recorder.record(image, vec![1, 2, 3], 1_000).unwrap();
        recorder.record(untyped, vec![4], 2_000).unwrap();
        recorder.record(image, vec![5, 6], 3_000).unwrap();
        recorder.record(odom, stamped.clone(), 4_000).unwrap();
        recorder.record(image, vec![8], 5_000).unwrap();
        recorder.finish().unwrap();

        let bytes = std::fs::read(&path).unwrap();
        let summary = mcap::Summary::read(&bytes).unwrap().unwrap();
        assert_eq!(summary.stats.unwrap().message_count, 5);

        let mut written = Vec::new();
        for message in mcap::MessageStream::new(&bytes).unwrap() {
            let message = message.unwrap();
            assert_eq!(
                message.channel.metadata["dimos.observation_time"],
                "publish_time"
            );
            written.push((
                message.channel.topic.clone(),
                message.channel.message_encoding.clone(),
                message.sequence,
                message.log_time,
                message.publish_time,
                message.data.to_vec(),
            ));
        }
        let image_topic = "dimos/color_image/sensor_msgs.Image";
        let odom_topic = "dimos/robot/odom/nav_msgs.Odometry";
        let expected = [
            (image_topic, "lcm", 0, 1_000, 1_000, vec![1, 2, 3]),
            ("dimos/agent_state", "", 0, 2_000, 2_000, vec![4]),
            (image_topic, "lcm", 1, 3_000, 3_000, vec![5, 6]),
            (
                odom_topic,
                "lcm",
                0,
                4_000,
                1_800_000_000_000_000_005,
                stamped,
            ),
            (image_topic, "lcm", 2, 5_000, 5_000, vec![8]),
        ]
        .map(
            |(topic, encoding, sequence, log_time, publish_time, data)| {
                (
                    topic.to_string(),
                    encoding.to_string(),
                    sequence,
                    log_time,
                    publish_time,
                    data,
                )
            },
        );
        assert_eq!(written, expected);
    }
}

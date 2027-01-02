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
//!
//! # Memory
//!
//! `record` never waits for the disk. A message is queued while the bytes in flight (the payload
//! and the queue entry of every message queued and not yet written) fit `Options::byte_budget`,
//! and is dropped and counted otherwise. So the recorder holds at most:
//!
//! - the byte budget, or one message when a single message is larger than it
//! - one open chunk, `Options::chunk_bytes` plus the message that filled it
//! - the MCAP index, which grows with the file by an entry per chunk for each channel in it
//! - a name and counts for each key with a message queued, at most `MAX_KEYS` of them
//! - whatever the caller's transport buffers before it calls `record`

use std::collections::{BTreeMap, HashMap};
use std::fmt;
use std::fs::{File, OpenOptions};
use std::io::{self, BufWriter};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};

use glob::{Pattern, PatternError};
use mcap::records::MessageHeader;
use mcap::{Compression, McapError, WriteOptions, Writer};
#[cfg(feature = "zenoh")]
use tokio::sync::Notify;

mod stamp;

/// The prefix dimos readers expect on a dimos topic.
const TOPIC_PREFIX: &str = "dimos/";

/// The most keys a file holds: one channel each, and MCAP numbers its channels with a u16.
pub const MAX_KEYS: usize = u16::MAX as usize + 1;

pub struct Options {
    /// The prefix of the run's keys, `dimos/` or `dimos-domains/<domain>/`.
    pub key_prefix: String,
    /// The most bytes of messages held between `record` and the file.
    pub byte_budget: usize,
    /// The uncompressed bytes of messages in each chunk of the file.
    pub chunk_bytes: u64,
    /// How hard zstd compresses each chunk.
    pub zstd_level: u32,
    /// zstd worker threads. Zero compresses on the writer thread.
    pub compression_threads: u32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Stats {
    /// Bytes of the messages queued and not yet written, each with its queue entry.
    pub bytes_in_flight: usize,
    /// When the newest written message was received, in Unix nanoseconds. Zero before the first.
    pub newest_written_ns: u64,
    /// Payload bytes handed to `record` since the recording started, dropped ones included.
    pub received_bytes: u64,
    /// Payload bytes written since the recording started.
    pub written_bytes: u64,
    /// Messages dropped on keys that had none queued before, which `keys` leaves out.
    pub dropped_on_new_keys: u64,
    pub keys: BTreeMap<String, KeyStats>,
}

/// Message counts of one key since the recording started.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct KeyStats {
    pub written: u64,
    pub dropped: u64,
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
            Self::Write(error) => {
                write!(f, "failed to write the recording: {error}")?;
                // mcap names the kind of failure, and the cause says which one it was, like a full disk.
                match std::error::Error::source(error) {
                    Some(cause) => write!(f, ": {cause}"),
                    None => Ok(()),
                }
            }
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

struct Key {
    name: String,
    written: AtomicU64,
    dropped: AtomicU64,
}

/// What the callers of `record` and the writer thread both touch.
struct Shared {
    byte_budget: usize,
    bytes_in_flight: AtomicUsize,
    dropped_on_new_keys: AtomicU64,
    newest_written_ns: AtomicU64,
    received_bytes: AtomicU64,
    written_bytes: AtomicU64,
    /// Set when the writer thread ends on an error. What is in flight then is never written.
    writer_stopped: AtomicBool,
    #[cfg(feature = "zenoh")]
    writer_failed: Arc<Notify>,
    keys: Mutex<HashMap<String, Arc<Key>>>,
}

impl Shared {
    fn known_key(&self, name: &str) -> Option<Arc<Key>> {
        self.keys.lock().unwrap().get(name).cloned()
    }

    /// The key called `name`, added when it is new. None when the file has no room for a key.
    fn key(&self, name: &str) -> Option<Arc<Key>> {
        let mut keys = self.keys.lock().unwrap();
        if let Some(key) = keys.get(name) {
            return Some(key.clone());
        }
        if keys.len() >= MAX_KEYS {
            return None;
        }
        let key = Arc::new(Key {
            name: name.to_owned(),
            written: AtomicU64::new(0),
            dropped: AtomicU64::new(0),
        });
        keys.insert(name.to_owned(), key.clone());
        Some(key)
    }

    fn stats(&self) -> Stats {
        let keys = self.keys.lock().unwrap();
        Stats {
            bytes_in_flight: self.bytes_in_flight.load(Ordering::Relaxed),
            newest_written_ns: self.newest_written_ns.load(Ordering::Relaxed),
            received_bytes: self.received_bytes.load(Ordering::Relaxed),
            written_bytes: self.written_bytes.load(Ordering::Relaxed),
            dropped_on_new_keys: self.dropped_on_new_keys.load(Ordering::Relaxed),
            keys: keys
                .values()
                .map(|key| {
                    let counts = KeyStats {
                        written: key.written.load(Ordering::Relaxed),
                        dropped: key.dropped.load(Ordering::Relaxed),
                    };
                    (key.name.clone(), counts)
                })
                .collect(),
        }
    }

    /// Count `bytes` as in flight if the budget has room for them.
    fn admit(&self, bytes: usize) -> bool {
        self.bytes_in_flight
            .fetch_update(Ordering::Relaxed, Ordering::Relaxed, |in_flight| {
                // A message larger than the whole budget still goes through, alone.
                let fits = in_flight == 0 || in_flight + bytes <= self.byte_budget;
                fits.then_some(in_flight + bytes)
            })
            .is_ok()
    }

    /// Take a message of `payload_bytes` out of the bytes in flight.
    fn release(&self, payload_bytes: usize) {
        self.bytes_in_flight
            .fetch_sub(held_bytes(payload_bytes), Ordering::Relaxed);
    }

    /// Count a dropped message against its key, or against the new keys when it has none yet.
    fn dropped(&self, key: Option<&Key>) {
        let counter = key.map_or(&self.dropped_on_new_keys, |key| &key.dropped);
        counter.fetch_add(1, Ordering::Relaxed);
    }
}

struct Sample {
    key: Arc<Key>,
    payload: Vec<u8>,
    reception_ns: u64,
}

/// What a queued message of `payload_bytes` holds, so one with no payload still takes room.
fn held_bytes(payload_bytes: usize) -> usize {
    payload_bytes + std::mem::size_of::<Sample>()
}

struct Channel {
    id: u16,
    sequence: u32,
}

pub struct Recorder {
    shared: Arc<Shared>,
    samples: Sender<Sample>,
    writer: JoinHandle<Result<(), Error>>,
}

impl Recorder {
    /// Create the file at `path` and start the thread that writes it. A file already there is
    /// never overwritten.
    pub fn create(path: impl AsRef<Path>, options: Options) -> Result<Self, Error> {
        let path = path.as_ref();
        let file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)
            .map_err(|error| Error::Create(path.to_owned(), error))?;
        Self::start(file, options, || {})
    }

    /// Start the thread that writes `file`, with `before_write` run on it ahead of each message.
    fn start(
        file: File,
        options: Options,
        before_write: impl FnMut() + Send + 'static,
    ) -> Result<Self, Error> {
        let writer = WriteOptions::new()
            .profile("dimos")
            .library("dimos-transport-recorder")
            .compression(Some(Compression::Zstd))
            .compression_level(options.zstd_level)
            .compression_threads(options.compression_threads)
            .chunk_size(Some(options.chunk_bytes))
            .create(BufWriter::new(file))
            .map_err(Error::Write)?;
        let shared = Arc::new(Shared {
            byte_budget: options.byte_budget,
            bytes_in_flight: AtomicUsize::new(0),
            dropped_on_new_keys: AtomicU64::new(0),
            newest_written_ns: AtomicU64::new(0),
            received_bytes: AtomicU64::new(0),
            written_bytes: AtomicU64::new(0),
            writer_stopped: AtomicBool::new(false),
            #[cfg(feature = "zenoh")]
            writer_failed: Arc::new(Notify::new()),
            keys: Mutex::new(HashMap::new()),
        });
        let (samples, received) = mpsc::channel();
        let writer = {
            let shared = shared.clone();
            thread::Builder::new()
                .name("transport-recorder-writer".into())
                .spawn(move || {
                    let written = write_file(writer, &options, &shared, received, before_write);
                    if written.is_err() {
                        shared.writer_stopped.store(true, Ordering::Relaxed);
                        #[cfg(feature = "zenoh")]
                        shared.writer_failed.notify_one();
                    }
                    written
                })
                .expect("failed to spawn the writer thread")
        };
        Ok(Self {
            shared,
            samples,
            writer,
        })
    }

    /// Queue one message published on `key`, received at `reception_ns` (Unix nanoseconds).
    ///
    /// `pieces` gives the payload's bytes in order, in as many pieces as the transport holds
    /// them in. It is asked twice: to measure the message, and to copy it once it has room.
    ///
    /// False when the message was dropped, because the byte budget had no room for it, or the
    /// file has `MAX_KEYS` keys and it is on another. Only a key with a message queued is kept,
    /// so keys that only ever have messages dropped take no memory.
    pub fn record<'a, Pieces>(
        &self,
        key: &str,
        pieces: impl Fn() -> Pieces,
        reception_ns: u64,
    ) -> Result<bool, Error>
    where
        Pieces: Iterator<Item = &'a [u8]>,
    {
        if self.shared.writer_stopped.load(Ordering::Relaxed) {
            return Err(Error::WriterStopped);
        }
        let bytes: usize = pieces().map(<[u8]>::len).sum();
        let shared = &self.shared;
        shared
            .received_bytes
            .fetch_add(bytes as u64, Ordering::Relaxed);
        if !shared.admit(held_bytes(bytes)) {
            shared.dropped(shared.known_key(key).as_deref());
            return Ok(false);
        }
        let Some(key) = shared.key(key) else {
            shared.release(bytes);
            shared.dropped(None);
            return Ok(false);
        };
        let mut payload = Vec::with_capacity(bytes);
        pieces().for_each(|piece| payload.extend_from_slice(piece));
        self.samples
            .send(Sample {
                key,
                payload,
                reception_ns,
            })
            .map_err(|_| Error::WriterStopped)?;
        Ok(true)
    }

    pub fn stats(&self) -> Stats {
        self.shared.stats()
    }

    /// Wake one waiter on a write error, even if no more messages arrive.
    /// The notification is retained until consumed. `finish` returns the error.
    #[cfg(feature = "zenoh")]
    pub fn writer_failed(&self) -> Arc<Notify> {
        Arc::clone(&self.shared.writer_failed)
    }

    /// Write everything queued, then the file's index, and wait until the disk has the file.
    /// Returns the counts with everything queued written.
    pub fn finish(self) -> Result<Stats, Error> {
        drop(self.samples);
        self.writer.join().expect("the writer thread panicked")?;
        Ok(self.shared.stats())
    }
}

/// Write every sample, then the file's index, and sync the file to the disk.
fn write_file(
    mut writer: Writer<BufWriter<File>>,
    options: &Options,
    shared: &Shared,
    samples: Receiver<Sample>,
    before_write: impl FnMut(),
) -> Result<(), Error> {
    let written = write_samples(&mut writer, options, shared, samples, before_write)
        .and_then(|()| writer.finish().map(drop).map_err(Error::Write));
    if written.is_err() {
        // mcap's writer finishes the file when it is dropped, and panics doing so after a failed write.
        std::mem::forget(writer);
        return written;
    }
    // Until this returns the kernel may still hold the end of the file, which a power cut would lose.
    let file = writer
        .into_inner()
        .into_inner()
        .map_err(|error| Error::Write(error.into_error().into()))?;
    file.sync_all().map_err(|error| Error::Write(error.into()))
}

fn write_samples(
    writer: &mut Writer<BufWriter<File>>,
    options: &Options,
    shared: &Shared,
    samples: Receiver<Sample>,
    mut before_write: impl FnMut(),
) -> Result<(), Error> {
    let mut channels: HashMap<String, Channel> = HashMap::new();
    for sample in samples {
        before_write();
        let key = &sample.key;
        if !channels.contains_key(&key.name) {
            let channel = add_channel(writer, &key.name, &options.key_prefix)?;
            channels.insert(key.name.clone(), channel);
        }
        let channel = channels.get_mut(&key.name).unwrap();
        let publish_time = stamp::read(&sample.payload).unwrap_or(sample.reception_ns);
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
        key.written.fetch_add(1, Ordering::Relaxed);
        shared
            .newest_written_ns
            .store(sample.reception_ns, Ordering::Relaxed);
        shared
            .written_bytes
            .fetch_add(sample.payload.len() as u64, Ordering::Relaxed);
        shared.release(sample.payload.len());
    }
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
    Ok(Channel { id, sequence: 0 })
}

/// The stream a key carries, as dimos readers name it: the key without the run's prefix and
/// its message type, with `/` written as `_`.
pub fn stream_name(key: &str, key_prefix: &str) -> String {
    let port = key.strip_prefix(key_prefix).unwrap_or(key);
    let port = match lcm_message_name(key) {
        Some(message_name) => port
            .strip_suffix(message_name)
            .map_or(port, |port| port.trim_end_matches('/')),
        None => port,
    };
    port.replace('/', "_")
}

/// The streams a recording keeps: those whose name one of the `--record-topics` globs matches.
pub struct Topics(Vec<Pattern>);

impl Topics {
    /// Read `globs` as Python's fnmatch reads them, which is what dimos checks them with.
    pub fn new<Glob: AsRef<str>>(globs: &[Glob]) -> Result<Self, PatternError> {
        let patterns = globs
            .iter()
            .map(|glob| Pattern::new(&fnmatch_glob(glob.as_ref())));
        Ok(Self(patterns.collect::<Result<_, _>>()?))
    }

    pub fn select(&self, stream: &str) -> bool {
        self.0.iter().any(|glob| glob.matches(stream))
    }
}

/// An fnmatch glob as the glob crate reads it. The two differ where the glob crate has paths in
/// mind: to fnmatch a run of stars is one star, and a bracket that nothing closes is itself.
fn fnmatch_glob(glob: &str) -> String {
    let chars: Vec<char> = glob.chars().collect();
    let mut read = String::with_capacity(glob.len());
    let mut at = 0;
    while at < chars.len() {
        match chars[at] {
            '*' => {
                read.push('*');
                at += chars[at..]
                    .iter()
                    .take_while(|character| **character == '*')
                    .count();
            }
            '[' => {
                // A set may be negated, and its first member may be a closing bracket.
                let mut members = at + 1;
                members += usize::from(chars.get(members) == Some(&'!'));
                members += usize::from(chars.get(members) == Some(&']'));
                let closed = chars
                    .get(members..)
                    .and_then(|rest| rest.iter().position(|character| *character == ']'));
                match closed {
                    Some(length) => {
                        let end = members + length + 1;
                        read.extend(&chars[at..end]);
                        at = end;
                    }
                    None => {
                        read.push_str("[[]");
                        at += 1;
                    }
                }
            }
            other => {
                read.push(other);
                at += 1;
            }
        }
    }
    read
}

/// The topic a key is written under. A typed key has the run's prefix written as `dimos/`, and
/// readers find the port and type from that. An untyped key is written without the prefix, and
/// readers name the stream by what is left.
fn topic(key: &str, key_prefix: &str) -> String {
    match key.strip_prefix(key_prefix) {
        Some(rest) if lcm_message_name(key).is_some() => format!("{TOPIC_PREFIX}{rest}"),
        Some(rest) => rest.to_owned(),
        None => key.to_owned(),
    }
}

/// The LCM message name a key ends in (`sensor_msgs.Image`), if its last segment is one.
fn lcm_message_name(key: &str) -> Option<&str> {
    let (_, name) = key.rsplit_once('/')?;
    let (package, message) = name.split_once('.')?;
    let is_word = |word: &str| {
        word.chars()
            .all(|character| character.is_ascii_alphanumeric() || character == '_')
    };
    let named = package.starts_with(|character: char| character.is_ascii_lowercase())
        && message.starts_with(|character: char| character.is_ascii_uppercase())
        && is_word(package)
        && is_word(message);
    named.then_some(name)
}

#[cfg(test)]
mod tests {
    use dimos_module::lcm_msgs::std_msgs;

    use super::*;

    /// A payload in one piece.
    fn whole<'a>(bytes: &'a [u8]) -> impl Fn() -> std::iter::Once<&'a [u8]> {
        move || std::iter::once(bytes)
    }

    #[test]
    fn records_each_key_on_its_own_channel() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("memory.mcap");
        let options = || Options {
            key_prefix: "dimos-domains/run-1/".into(),
            byte_budget: 1024,
            chunk_bytes: 1024 * 1024,
            zstd_level: 1,
            compression_threads: 0,
        };
        let recorder = Recorder::create(&path, options()).unwrap();
        assert!(matches!(
            Recorder::create(&path, options()),
            Err(Error::Create(..))
        ));

        let image = "dimos-domains/run-1/color_image/sensor_msgs.Image";
        let odom = "dimos-domains/run-1/robot/odom/nav_msgs.Odometry";
        let untyped = "dimos-domains/run-1/agent_state";
        let stamped = dimos_module::lcm_msgs::nav_msgs::Odometry {
            header: std_msgs::Header {
                seq: 7,
                stamp: std_msgs::Time {
                    sec: 1_800_000_000,
                    nsec: 5,
                },
                ..Default::default()
            },
            ..Default::default()
        }
        .encode();
        recorder.record(image, whole(&[1, 2, 3]), 1_000).unwrap();
        recorder.record(untyped, whole(&[4]), 2_000).unwrap();
        // A payload the transport holds in two pieces.
        let pieces = || [&[5_u8][..], &[6][..]].into_iter();
        recorder.record(image, pieces, 3_000).unwrap();
        recorder.record(odom, whole(&stamped), 4_000).unwrap();
        recorder.record(image, whole(&[8]), 5_000).unwrap();
        recorder.finish().unwrap();
        assert_eq!(stream_name(odom, "dimos-domains/run-1/"), "robot_odom");
        assert_eq!(stream_name(untyped, "dimos-domains/run-1/"), "agent_state");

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
            ("agent_state", "", 0, 2_000, 2_000, vec![4]),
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

    #[test]
    fn reads_topic_globs_as_fnmatch_does() {
        let selects = |glob: &str, stream: &str| Topics::new(&[glob]).unwrap().select(stream);
        assert!(selects("o?om", "odom"));
        assert!(selects("[a-c]x", "bx"));
        assert!(selects("[!c]*", "odom") && !selects("[!c]*", "color_image"));
        // Where the glob crate alone reads another grammar, or none.
        assert!(selects("odom**", "odom_filtered"));
        assert!(selects("[abc", "[abc") && !selects("[abc", "a"));
        // Only an exclamation mark negates a set.
        assert!(selects("[^c]*", "color_image") && !selects("[^c]*", "odom"));
        assert!(!selects("[[:alpha:]]x", "ax"));
        assert!(Topics::new(&["rear_*", "odom"]).unwrap().select("odom"));
    }

    #[test]
    fn drops_over_the_byte_budget_and_counts_them_per_key() {
        let dir = tempfile::tempdir().unwrap();
        let options = Options {
            key_prefix: "dimos/".into(),
            // Room for two of the messages below, and not for a third.
            byte_budget: 2 * held_bytes(10) + 5,
            chunk_bytes: 1024 * 1024,
            zstd_level: 1,
            compression_threads: 0,
        };
        // The writer waits for a release before each message.
        let (release, released) = mpsc::channel::<()>();
        let file = File::create(dir.path().join("memory.mcap")).unwrap();
        let recorder = Recorder::start(file, options, move || {
            // A dropped sender releases every message after it.
            released.recv().unwrap_or(());
        })
        .unwrap();

        let (odom, scan) = ("dimos/odom", "dimos/scan");
        assert!(recorder.record(odom, whole(&[0; 10]), 1).unwrap());
        assert!(recorder.record(scan, whole(&[0; 10]), 2).unwrap());
        assert!(!recorder.record(odom, whole(&[0; 10]), 3).unwrap());
        assert!(!recorder.record(scan, whole(&[0; 10]), 4).unwrap());
        assert!(!recorder.record(scan, whole(&[0; 10]), 5).unwrap());
        assert_eq!(recorder.stats().bytes_in_flight, 2 * held_bytes(10));

        release.send(()).unwrap();
        while recorder.stats().bytes_in_flight != held_bytes(10) {
            thread::yield_now();
        }
        assert!(recorder.record(odom, whole(&[0; 10]), 6).unwrap());

        let counts = |written, dropped| KeyStats { written, dropped };
        let stats = recorder.stats();
        assert_eq!(stats.newest_written_ns, 1);
        assert_eq!((stats.received_bytes, stats.written_bytes), (60, 10));
        assert_eq!(stats.keys[odom], counts(1, 1));
        assert_eq!(stats.keys[scan], counts(0, 2));

        drop(release);
        // The counts finish returns include what was still queued.
        let finished = recorder.finish().unwrap();
        assert_eq!(finished.bytes_in_flight, 0);
        assert_eq!(finished.keys[odom], counts(2, 1));
        assert_eq!(finished.keys[scan], counts(1, 2));
    }

    #[test]
    fn a_message_with_no_payload_takes_room_in_the_budget() {
        let dir = tempfile::tempdir().unwrap();
        let options = Options {
            key_prefix: "dimos/".into(),
            byte_budget: 2 * held_bytes(0),
            chunk_bytes: 1024 * 1024,
            zstd_level: 1,
            compression_threads: 0,
        };
        // The writer never gets to a message.
        let (release, released) = mpsc::channel::<()>();
        let file = File::create(dir.path().join("memory.mcap")).unwrap();
        let recorder = Recorder::start(file, options, move || {
            // A dropped sender releases every message after it.
            released.recv().unwrap_or(());
        })
        .unwrap();

        let state = "dimos/agent_state";
        assert!(recorder.record(state, whole(&[]), 1).unwrap());
        assert!(recorder.record(state, whole(&[]), 2).unwrap());
        assert!(!recorder.record(state, whole(&[]), 3).unwrap());

        drop(release);
        recorder.finish().unwrap();
    }

    #[test]
    fn keys_that_only_had_messages_dropped_are_not_kept() {
        let dir = tempfile::tempdir().unwrap();
        let options = Options {
            key_prefix: "dimos/".into(),
            byte_budget: held_bytes(10),
            chunk_bytes: 1024 * 1024,
            zstd_level: 1,
            compression_threads: 0,
        };
        let (release, released) = mpsc::channel::<()>();
        let file = File::create(dir.path().join("memory.mcap")).unwrap();
        let recorder = Recorder::start(file, options, move || {
            // A dropped sender releases every message after it.
            released.recv().unwrap_or(());
        })
        .unwrap();

        assert!(recorder.record("dimos/odom", whole(&[0; 10]), 1).unwrap());
        for number in 0..100 {
            let key = format!("dimos/flood_{number}");
            assert!(!recorder.record(&key, whole(&[0; 10]), 2).unwrap());
        }
        let stats = recorder.stats();
        assert_eq!(stats.keys.len(), 1);
        assert_eq!(stats.dropped_on_new_keys, 100);

        drop(release);
        recorder.finish().unwrap();
    }

    #[cfg(any(feature = "zenoh", target_os = "linux"))]
    fn paused_writer(file: File) -> (Recorder, Sender<()>) {
        let options = Options {
            key_prefix: "dimos/".into(),
            byte_budget: 10,
            chunk_bytes: 1024 * 1024,
            zstd_level: 1,
            compression_threads: 0,
        };
        // Dropping the sender lets the writer process every queued message.
        let (release, released) = mpsc::channel();
        let recorder =
            Recorder::start(file, options, move || released.recv().unwrap_or(())).unwrap();
        (recorder, release)
    }

    #[cfg(feature = "zenoh")]
    async fn failure_reported(signal: &Notify) -> bool {
        tokio::select! {
            biased;
            () = signal.notified() => true,
            () = std::future::ready(()) => false,
        }
    }

    #[cfg(feature = "zenoh")]
    #[tokio::test]
    async fn reports_a_write_failure_without_another_sample() {
        // The header fits in the buffer. The first channel forces a write to a read-only file.
        let file = tempfile::NamedTempFile::new().unwrap();
        let (recorder, release) = paused_writer(File::open(file.path()).unwrap());
        let writer_failed = recorder.writer_failed();
        assert!(recorder.record("dimos/scan", whole(&[0; 10]), 1).unwrap());
        assert!(!failure_reported(&writer_failed).await);
        drop(release);
        // The writer can fail before the main task starts waiting. Keep `samples` open so it
        // exits only on the write error, bound the wait, and join to establish happens-before.
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while !recorder.writer.is_finished() {
            assert!(std::time::Instant::now() < deadline, "writer did not fail");
            thread::yield_now();
        }
        assert!(matches!(
            recorder.writer.join().expect("the writer thread panicked"),
            Err(Error::Write(McapError::Io(_)))
        ));
        assert!(recorder.shared.writer_stopped.load(Ordering::Relaxed));
        assert!(failure_reported(&writer_failed).await);
        drop(recorder.samples);
    }

    #[cfg(feature = "zenoh")]
    #[tokio::test]
    async fn silence_drops_and_orderly_shutdown_do_not_report_failure() {
        let (recorder, release) = paused_writer(tempfile::tempfile().unwrap());
        let writer_failed = recorder.writer_failed();
        assert!(!failure_reported(&writer_failed).await);
        let scan = "dimos/scan";
        assert!(recorder.record(scan, whole(&[0; 10]), 1).unwrap());
        assert!(!recorder.record(scan, whole(&[0; 10]), 2).unwrap());
        drop(release);
        let stats = recorder.finish().unwrap();
        assert_eq!(stats.keys[scan].written, 1);
        assert_eq!(stats.keys[scan].dropped, 1);
        assert!(!failure_reported(&writer_failed).await);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn stops_recording_when_the_file_cannot_be_written() {
        // Every write to this device fails as a full disk does.
        let file = OpenOptions::new().write(true).open("/dev/full").unwrap();
        let (recorder, release) = paused_writer(file);

        let scan = "dimos/scan";
        assert!(recorder.record(scan, whole(&[0; 10]), 1).unwrap());
        drop(release);
        // The budget stays full: the queued message is never written.
        // Wait on the flag `record` reads so same-thread coherence guarantees it observes true.
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while !recorder.shared.writer_stopped.load(Ordering::Relaxed) {
            assert!(std::time::Instant::now() < deadline, "writer did not stop");
            thread::yield_now();
        }
        let stopped = recorder.record(scan, whole(&[0; 10]), 2).unwrap_err();
        assert!(matches!(stopped, Error::WriterStopped));
        assert!(matches!(recorder.finish(), Err(Error::Write(_))));
    }
}

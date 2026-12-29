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

//! Records one zenoh key prefix into an MCAP: config on stdin, "ready" on stdout, state in a locked state file.

use std::collections::HashSet;
use std::fs::{self, OpenOptions};
use std::io::{self, BufRead, Write};
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::{Arc, Mutex, RwLock};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use dimos_module::lcm_msgs::common_msgs::SampleHeader;
use dimos_module::time::Clock;
use dimos_module::warn_throttled;
use dimos_module::zenoh::{open_session, SessionSettings};
use dimos_transport_recorder::{stream_name, Options, Recorder, Stats, Topics};
use serde::Deserialize;
use tokio::signal::unix::{signal, SignalKind};
use tokio::sync::Notify;
use tracing::{error, info, warn};
use tracing_subscriber::EnvFilter;
use zenoh::sample::{Sample, SampleKind};

// glibc keeps the memory of freed large messages, so the process grows on a long run.
#[global_allocator]
static GLOBAL: mimalloc::MiMalloc = mimalloc::MiMalloc;

/// Everything the recorder is told. Python owns every value.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Config {
    clock_topic: Option<String>,
    /// The prefix of the run's keys, `dimos/` or `dimos-domains/<domain>/`. Every key under it is recorded.
    key_prefix: String,
    /// Globs on the stream name, which comes from the key. A key is recorded when one matches its stream.
    topics: Vec<String>,
    output: PathBuf,
    log: PathBuf,
    /// Holds `recording`, `finishing` or `finished`, replaced whole on each change.
    state: PathBuf,
    /// Locked for as long as the recorder runs, so others can wait for it to exit.
    lock: PathBuf,
    byte_budget: usize,
    chunk_bytes: u64,
    zstd_level: u32,
    compression_threads: u32,
    /// How often it checks whether the watched process is still there.
    watch_period_s: f64,
    /// How often it logs its health.
    health_period_s: f64,
    /// The least time between two warnings of dropped messages on one key.
    drop_warning_period_s: f64,
    /// The recording ends when this process does.
    watch_pid: i32,
    /// The session settings dimos sends every native module.
    session: SessionSettings,
}

/// The recorder while it runs. Empty once the file is being finished.
type Recording = Arc<RwLock<Option<Recorder>>>;

/// Which of the run's keys are recorded.
struct Selection {
    clock: Option<(String, Clock)>,
    key_prefix: String,
    topics: Topics,
    /// The keys recorded so far, so each is logged once. Only keys the recorder kept are added.
    seen: RwLock<HashSet<String>>,
}

impl Selection {
    fn selects(&self, key: &str) -> bool {
        self.topics.select(&stream_name(key, &self.key_prefix))
    }

    /// True the first time it is asked about `key`.
    fn is_new(&self, key: &str) -> bool {
        !self.seen.read().unwrap().contains(key)
            && self.seen.write().unwrap().insert(key.to_owned())
    }
}

fn main() -> ExitCode {
    let config = match read_config() {
        Ok(config) => config,
        Err(error) => {
            eprintln!("transport recorder: {error}");
            return ExitCode::from(2);
        }
    };
    if let Err(error) = init_logging(&config.log) {
        eprintln!(
            "transport recorder: cannot log to {}: {error}",
            config.log.display()
        );
        return ExitCode::from(2);
    }
    let runtime = tokio::runtime::Runtime::new().expect("failed to start the runtime");
    match runtime.block_on(run(&config)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            error!(error = %error, "transport recorder failed");
            ExitCode::FAILURE
        }
    }
}

fn read_config() -> Result<Config, String> {
    let mut line = String::new();
    io::stdin()
        .lock()
        .read_line(&mut line)
        .map_err(|error| format!("cannot read the config from stdin: {error}"))?;
    serde_json::from_str(line.trim()).map_err(|error| format!("cannot read the config: {error}"))
}

fn init_logging(path: &Path) -> io::Result<()> {
    let file = OpenOptions::new().create(true).append(true).open(path)?;
    let filter = EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info"));
    tracing_subscriber::fmt()
        .json()
        .with_writer(Mutex::new(file))
        .with_env_filter(filter)
        .init();
    Ok(())
}

async fn run(config: &Config) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let selection = Selection {
        clock: config.clock_topic.as_ref().map(|topic| {
            (
                format!(
                    "{}{}/common_msgs.SampleHeader",
                    config.key_prefix,
                    topic.trim_matches('/')
                ),
                Clock::simulated(),
            )
        }),
        key_prefix: config.key_prefix.clone(),
        topics: Topics::new(&config.topics)?,
        seen: RwLock::new(HashSet::new()),
    };
    let options = Options {
        key_prefix: config.key_prefix.clone(),
        byte_budget: config.byte_budget,
        chunk_bytes: config.chunk_bytes,
        zstd_level: config.zstd_level,
        compression_threads: config.compression_threads,
    };
    let drop_warning_period = Duration::from_secs_f64(config.drop_warning_period_s);
    let _lock = hold_lock(&config.lock)?;
    let recording: Recording = Arc::new(RwLock::new(Some(Recorder::create(
        &config.output,
        options,
    )?)));
    let writer_failed = Arc::new(Notify::new());
    // Before the ready line, which says that a signal now finishes the file.
    let mut sigterm = signal(SignalKind::terminate())?;
    let mut sigint = signal(SignalKind::interrupt())?;

    let session = open_session(&config.session).await?;
    let key_expr = format!("{}**", config.key_prefix);
    let subscriber = {
        let (recording, writer_failed) = (Arc::clone(&recording), Arc::clone(&writer_failed));
        session
            .declare_subscriber(&key_expr)
            .callback(move |sample| {
                if record(&recording, &sample, &selection, drop_warning_period).is_err() {
                    writer_failed.notify_one();
                }
            })
            .await?
    };
    write_state(&config.state, "recording")?;
    info!(key_expr, output = %config.output.display(), watch_pid = config.watch_pid, "transport recorder ready");
    // Whoever started it may be gone by now, and only waited for this line while it was there.
    if let Err(error) = writeln!(io::stdout(), "ready").and_then(|()| io::stdout().flush()) {
        warn!(%error, "could not say that the recorder is ready");
    }

    let health = tokio::spawn(report_health(
        Arc::clone(&recording),
        config.output.clone(),
        Duration::from_secs_f64(config.health_period_s),
    ));
    let reason = tokio::select! {
        _ = sigterm.recv() => "SIGTERM",
        _ = sigint.recv() => "SIGINT",
        () = exited(config.watch_pid, Duration::from_secs_f64(config.watch_period_s)) => "the watched process exited",
        () = writer_failed.notified() => "the writer stopped",
    };
    write_state(&config.state, "finishing")?;
    info!(reason, "finishing the recording");

    health.abort();
    // The file is finished whatever the teardown returns.
    if let Err(error) = subscriber.undeclare().await {
        warn!(%error, "could not undeclare the subscriber");
    }
    if let Err(error) = session.close().await {
        warn!(%error, "could not close the zenoh session");
    }
    let recorder = recording
        .write()
        .unwrap()
        .take()
        .expect("the recording is finished once");
    let stats = recorder.finish()?;
    info!(
        written = stats.keys.values().map(|key| key.written).sum::<u64>(),
        dropped =
            stats.keys.values().map(|key| key.dropped).sum::<u64>() + stats.dropped_on_new_keys,
        file_mb = megabytes(file_bytes(&config.output)),
        "transport recorder finished"
    );
    write_state(&config.state, "finished")?;
    Ok(())
}

/// Lock `path` for as long as the returned file is open. Fails when another process holds it.
fn hold_lock(path: &Path) -> io::Result<fs::File> {
    // Never truncated: what is in it is never read, only its lock.
    let file = OpenOptions::new()
        .create(true)
        .truncate(false)
        .write(true)
        .open(path)?;
    if unsafe { libc::flock(file.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(file)
}

/// Replace the state file with `state`, so a reader sees the old state or the new one whole.
fn write_state(path: &Path, state: &str) -> io::Result<()> {
    let written = path.with_extension("new");
    fs::write(&written, state)?;
    fs::rename(&written, path)
}

/// Hand one sample to the recorder. An error when the recorder's writer has stopped.
fn record(
    recording: &Recording,
    sample: &Sample,
    selection: &Selection,
    drop_warning_period: Duration,
) -> Result<(), dimos_transport_recorder::Error> {
    if sample.kind() != SampleKind::Put {
        return Ok(());
    }
    let key = sample.key_expr().as_str();
    // Clock ticks must reach the recorder even when excluded by the topic filter.
    let sim_ns = selection.clock.as_ref().map(|(topic, clock)| {
        if key == topic {
            if let Ok(header) = SampleHeader::decode(&sample.payload().to_bytes()) {
                clock.advance(header);
            }
        }
        clock.time_ns() as u64
    });
    if !selection.selects(key) {
        return Ok(());
    }
    let recording = recording.read().unwrap();
    let Some(recorder) = recording.as_ref() else {
        return Ok(());
    };
    // A large message arrives in pieces, and joining them is a copy the recorder makes only when it keeps the message.
    if recorder.record_at(key, || sample.payload().slices(), now_ns(), sim_ns)? {
        // Logged once the message is with the recorder, so a key in the log is a key in the file.
        if selection.is_new(key) {
            info!(key, "recording a key");
        }
    } else {
        warn_throttled!(
            drop_warning_period,
            key,
            "dropped a message: the byte budget or the file's keys are full"
        );
    }
    Ok(())
}

fn now_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |since| since.as_nanos() as u64)
}

/// Returns once the process has exited.
async fn exited(pid: i32, period: Duration) {
    let alive = || {
        // Signal 0 only asks whether the process is there. EPERM means it is, under another user.
        let reached = unsafe { libc::kill(pid, 0) } == 0;
        let there = reached || io::Error::last_os_error().raw_os_error() == Some(libc::EPERM);
        there && !is_zombie(pid)
    };
    while alive() {
        tokio::time::sleep(period).await;
    }
}

/// Whether the process has exited and only waits for its parent to collect it.
#[cfg(target_os = "linux")]
fn is_zombie(pid: i32) -> bool {
    let Ok(stat) = fs::read_to_string(format!("/proc/{pid}/stat")) else {
        return false;
    };
    // The state follows the name, which is in parentheses and may itself hold any character.
    stat.rsplit_once(") ")
        .is_some_and(|(_, state)| state.starts_with('Z'))
}

/// Whether the process has exited and only waits for its parent to collect it.
#[cfg(target_os = "macos")]
fn is_zombie(pid: i32) -> bool {
    let mut info = std::mem::MaybeUninit::<libc::proc_bsdinfo>::zeroed();
    let size = std::mem::size_of::<libc::proc_bsdinfo>() as libc::c_int;
    // The kernel looks among the zombies only when the argument is not zero.
    let read = unsafe {
        libc::proc_pidinfo(
            pid,
            libc::PROC_PIDTBSDINFO,
            1,
            info.as_mut_ptr().cast(),
            size,
        )
    };
    read == size && unsafe { info.assume_init() }.pbi_status == libc::SZOMB
}

fn megabytes(bytes: u64) -> f64 {
    bytes as f64 / 1e6
}

fn file_bytes(path: &Path) -> u64 {
    fs::metadata(path).map_or(0, |metadata| metadata.len())
}

/// This process's resident memory, where the system says.
fn rss_bytes() -> Option<u64> {
    let statm = fs::read_to_string("/proc/self/statm").ok()?;
    let pages: u64 = statm.split(' ').nth(1)?.parse().ok()?;
    Some(pages * unsafe { libc::sysconf(libc::_SC_PAGESIZE) } as u64)
}

/// Log the recorder's state once a period: one line in all, and one for each key that had messages.
async fn report_health(recording: Recording, output: PathBuf, period: Duration) {
    let mut last = Stats::default();
    let mut last_at = Instant::now();
    loop {
        tokio::time::sleep(period).await;
        let Some(stats) = recording.read().unwrap().as_ref().map(Recorder::stats) else {
            return;
        };
        let seconds = last_at.elapsed().as_secs_f64();
        last_at = Instant::now();
        let (mut written, mut dropped) = (0, stats.dropped_on_new_keys - last.dropped_on_new_keys);
        for (key, counts) in &stats.keys {
            let before = last.keys.get(key).copied().unwrap_or_default();
            let (key_written, key_dropped) = (
                counts.written - before.written,
                counts.dropped - before.dropped,
            );
            if key_written + key_dropped > 0 {
                info!(
                    key,
                    written = key_written,
                    dropped = key_dropped,
                    "transport recorder key"
                );
            }
            written += key_written;
            dropped += key_dropped;
        }
        let lag_s = match stats.bytes_in_flight {
            0 => 0.0,
            _ => now_ns().saturating_sub(stats.newest_written_ns) as f64 / 1e9,
        };
        info!(
            rss_mb = rss_bytes().map(megabytes),
            in_flight_mb = megabytes(stats.bytes_in_flight as u64),
            input_mb_s = megabytes(stats.received_bytes - last.received_bytes) / seconds,
            written_mb_s = megabytes(stats.written_bytes - last.written_bytes) / seconds,
            lag_s,
            file_mb = megabytes(file_bytes(&output)),
            written,
            dropped,
            "transport recorder health"
        );
        last = stats;
    }
}

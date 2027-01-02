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

//! What both replays record and read: timings, closures, event dumps, keyframe clouds and precomputed candidates.

use std::io::Write;
use std::time::Instant;

use dimos_gsc_pgo::closure_candidate::{read_candidates, ClosureCandidate};
use dimos_gsc_pgo::gsc_pgo::{CloudWithPose, GscPgo};
use dimos_gsc_pgo::loop_overlap::LoopOverlap;
use dimos_gsc_pgo::publish::{append_pose_changes, closure_edge_records, HeardPoses};

/// What both replays record: loop-overlap pressures, per-keyframe timings and closures, and the `--event-dump` files.
pub(crate) struct Recorder {
    pub(crate) heard: HeardPoses,
    pub(crate) events: Option<(std::fs::File, std::fs::File)>,
    pub(crate) edges_written: usize,
    pub(crate) closures: usize,
    pub(crate) keyframe_scan_thread_ms: Vec<f32>,
    pub(crate) keyframe_gnc_ms: Vec<f32>,
    pub(crate) loop_overlap: Vec<(f64, LoopOverlap, usize)>,
    /// Per scan, ms of the scan thread's own work, and the thread waits when the current scan began.
    pub(crate) scan_thread_ms: Vec<f32>,
    pub(crate) step_waits_s: f64,
    /// `--keyframe-clouds`: every keyframe's cloud as place recognition indexes it.
    pub(crate) keyframe_clouds: Option<std::io::BufWriter<std::fs::File>>,
    /// `--closure-candidates`: the precomputed candidates, by query time, and how many were handed over.
    pub(crate) closure_candidates: Vec<ClosureCandidate>,
    pub(crate) candidates_fed: usize,
    /// `--scan-context`: the module, streamed (keyframe records to its stdin, each one's candidates back).
    pub(crate) scan_context: Option<ScanContextStream>,
    /// With a premap and `--event-dump`: `<dump>.premap` JSON lines (the premap, each cross-map event, its map poses as solves move them).
    pub(crate) premap_log: Option<(std::io::BufWriter<std::fs::File>, usize, u64)>,
    pub(crate) event_dump: Option<std::path::PathBuf>,
    /// The premap file (`--premap`), named in the premap log's header so a replay can draw its keyframes' clouds.
    pub(crate) premap_db: Option<std::path::PathBuf>,
}

impl Recorder {
    pub(crate) fn new(
        event_dump: Option<&std::path::Path>,
        (min_shift_m, min_turn_rad): (f64, f64),
    ) -> Result<Recorder, String> {
        let create = |suffix: &str, path: &std::path::Path| {
            std::fs::File::create(format!("{}{suffix}", path.display()))
                .map_err(|error| format!("create {suffix} dump: {error}"))
        };
        let events = match event_dump {
            Some(path) => Some((create(".closures", path)?, create(".edges", path)?)),
            None => None,
        };
        Ok(Recorder {
            heard: HeardPoses::new(min_shift_m, min_turn_rad),
            events,
            edges_written: 0,
            closures: 0,
            keyframe_scan_thread_ms: Vec::new(),
            keyframe_gnc_ms: Vec::new(),
            keyframe_clouds: None,
            closure_candidates: Vec::new(),
            candidates_fed: 0,
            scan_context: None,
            loop_overlap: Vec::new(),
            scan_thread_ms: Vec::new(),
            step_waits_s: 0.0,
            premap_log: None,
            event_dump: event_dump.map(|path| path.to_path_buf()),
            premap_db: None,
        })
    }

    /// `add_key_pose`, keeping each new pressure; returns whether the scan became a keyframe.
    pub(crate) fn add_scan(
        &mut self,
        pgo: &mut GscPgo,
        cloud_with_pose: &CloudWithPose,
        ts: f64,
    ) -> bool {
        let (started, waits) = (Instant::now(), pgo.thread_waits_s());
        let keyframe = pgo.add_key_pose(cloud_with_pose);
        self.step_waits_s = waits;
        self.scan_thread_ms.push(
            ((started.elapsed().as_secs_f64() - (pgo.thread_waits_s() - waits)) * 1e3) as f32,
        );
        if let Some((scan, overlap)) = pgo.pressure() {
            if self
                .loop_overlap
                .last()
                .is_none_or(|(_, _, sent)| *sent != scan)
            {
                self.loop_overlap.push((ts, overlap, scan));
            }
        }
        if keyframe {
            self.heard.add_new(pgo.key_poses());
            self.place_recognition(pgo);
        }
        keyframe
    }

    /// Open the place-recognition files: keyframe clouds to write (with the scan context config beside them), candidates to feed.
    pub(crate) fn open_place_recognition(
        &mut self,
        keyframe_clouds: Option<&std::path::Path>,
        closure_candidates: Option<&std::path::Path>,
        scan_context: &serde_json::Value,
    ) -> Result<(), String> {
        if let Some(path) = keyframe_clouds {
            let file =
                std::fs::File::create(path).map_err(|error| format!("create {path:?}: {error}"))?;
            self.keyframe_clouds = Some(std::io::BufWriter::new(file));
            let config_path = format!("{}.json", path.display());
            let json =
                serde_json::to_string_pretty(scan_context).map_err(|error| error.to_string())?;
            std::fs::write(&config_path, json)
                .map_err(|error| format!("write {config_path}: {error}"))?;
        }
        if let Some(path) = closure_candidates {
            let bytes = std::fs::read(path).map_err(|error| format!("read {path:?}: {error}"))?;
            self.closure_candidates =
                read_candidates(&bytes).map_err(|error| format!("parse {path:?}: {error}"))?;
            self.closure_candidates
                .sort_by(|first, second| first.query_time.total_cmp(&second.query_time));
        }
        Ok(())
    }

    /// Start `scan-context-offline --stream` as the scan_context module (with the premap's keyframes, if any).
    pub(crate) fn start_scan_context(
        &mut self,
        binary: &std::path::Path,
        config: &std::path::Path,
        premap_keyframes: Option<&std::path::PathBuf>,
    ) -> Result<(), String> {
        let mut command = std::process::Command::new(binary);
        command.arg("--stream").arg("--config").arg(config);
        if let Some(path) = premap_keyframes {
            command.arg("--premap-keyframes").arg(path);
        }
        let mut child = command
            .stdin(std::process::Stdio::piped())
            .stdout(std::process::Stdio::piped())
            .spawn()
            .map_err(|error| format!("start {binary:?}: {error}"))?;
        let (input, output) = (child.stdin.take(), child.stdout.take());
        self.scan_context = Some(ScanContextStream {
            input: std::io::BufWriter::new(input.expect("piped")),
            output: std::io::BufReader::new(output.expect("piped")),
            child,
        });
        Ok(())
    }

    /// A new keyframe: write its cloud, and hand over the candidates for it (they arrive with it, as from a module that never lags).
    fn place_recognition(&mut self, pgo: &mut GscPgo) {
        let time = pgo
            .key_poses()
            .last()
            .map_or(f64::NAN, |keyframe_pose| keyframe_pose.time);
        if let Some(stream) = &mut self.scan_context {
            let cloud = pgo.newest_keyframe_cloud().map(|cloud| &cloud[..]);
            let answered = stream.answer(time, pgo.look_alike_pressure() as f32, cloud);
            match answered {
                Ok(candidates) => candidates
                    .into_iter()
                    .for_each(|candidate| pgo.add_closure_candidate(candidate)),
                Err(error) => {
                    eprintln!(
                        "pgo-eval: the scan context stream failed, no more candidates: {error}"
                    );
                    self.scan_context = None;
                }
            }
        }
        if let Some(out) = &mut self.keyframe_clouds {
            let cloud = pgo.newest_keyframe_cloud().map(|cloud| &cloud[..]);
            // the pressure GSC had when it made the keyframe, as its `pressure` output last sent it
            let pressure = pgo.look_alike_pressure() as f32;
            let written = write_keyframe(out, time, pressure, cloud);
            if let Err(error) = written {
                eprintln!("pgo-eval: writing the keyframe clouds failed: {error}");
                self.keyframe_clouds = None;
            }
        }
        while let Some(candidate) = self
            .closure_candidates
            .get(self.candidates_fed)
            .filter(|candidate| candidate.query_time <= time)
        {
            pgo.add_closure_candidate(candidate.clone());
            self.candidates_fed += 1;
        }
    }

    /// After a keyframe's closure search: count its closure and time the scan thread, run `solve` (timed), then dump.
    pub(crate) fn keyframe_done(
        &mut self,
        pgo: &mut GscPgo,
        step_started: Instant,
        ts: f64,
        solve: impl FnOnce(&mut GscPgo),
    ) -> Result<(), String> {
        let had_closure = pgo.has_closure();
        if had_closure {
            self.closures += 1;
        }
        self.keyframe_scan_thread_ms
            .push((step_started.elapsed().as_secs_f64() * 1e3) as f32);
        let gnc_started = Instant::now();
        solve(pgo);
        self.keyframe_gnc_ms
            .push((gnc_started.elapsed().as_secs_f64() * 1e3) as f32);
        // this keyframe's scan: its add_key_pose, closure search and solve steps, the waits left out
        if let Some(last) = self.scan_thread_ms.last_mut() {
            *last = ((step_started.elapsed().as_secs_f64()
                - (pgo.thread_waits_s() - self.step_waits_s))
                * 1e3) as f32;
        }
        self.dump(pgo, ts)
    }

    /// With `--event-dump`, append pose changes (once a keyframe moved past the event thresholds, as the module publishes) and the new closure-edge events.
    pub(crate) fn dump(&mut self, pgo: &GscPgo, ts: f64) -> Result<(), String> {
        self.dump_premap(pgo, ts)
            .map_err(|error| format!("write premap dump: {error}"))?;
        let Some((events, edges)) = &mut self.events else {
            return Ok(());
        };
        if let Some(changes) = self.heard.take_changes(pgo.key_poses()) {
            append_pose_changes(events, ts, &changes)
                .map_err(|error| format!("write event dump: {error}"))?;
        }
        let new_edges = &pgo.closure_edge_events()[self.edges_written..];
        if !new_edges.is_empty() {
            edges
                .write_all(&closure_edge_records(new_edges, pgo.key_poses()))
                .map_err(|error| format!("write edge dump: {error}"))?;
            self.edges_written += new_edges.len();
        }
        Ok(())
    }

    /// The premap replay log: a header (its keyframes in its frame), each new cross-map event, each premap pose change at `ts`.
    fn dump_premap(&mut self, pgo: &GscPgo, ts: f64) -> std::io::Result<()> {
        let (Some(premap), Some(path)) = (pgo.premap(), &self.event_dump) else {
            return Ok(());
        };
        let yaw = |rotation: &dimos_gsc_pgo::mat3::Mat3| rotation[1][0].atan2(rotation[0][0]);
        let round = |value: f64| (value * 1000.0).round() / 1000.0;
        if self.premap_log.is_none() {
            let mut out = std::io::BufWriter::new(std::fs::File::create(format!(
                "{}.premap",
                path.display()
            ))?);
            let keyframes: Vec<[f64; 5]> = premap
                .keyframes
                .iter()
                .map(|keyframe| {
                    [
                        keyframe.time,
                        round(keyframe.position[0]),
                        round(keyframe.position[1]),
                        round(keyframe.position[2]),
                        round(yaw(&keyframe.rotation)),
                    ]
                })
                .collect();
            writeln!(
                out,
                "{}",
                serde_json::json!({
                    "kind": "premap", "name": premap.name, "keyframes": keyframes,
                    "db": self.premap_db.as_ref().and_then(|db_path| std::fs::canonicalize(db_path).ok()),
                })
            )?;
            self.premap_log = Some((out, 0, 0));
        }
        let (out, written, version) = self.premap_log.as_mut().expect("opened above");
        for event in &pgo.relocalization_events()[*written..] {
            let finite = |value: f64| {
                if value.is_finite() {
                    Some(round(value))
                } else {
                    None
                }
            };
            writeln!(
                out,
                "{}",
                serde_json::json!({
                    "kind": "event", "t": event.time, "source": event.source, "target": event.target,
                    "outcome": event.outcome, "confidence": finite(event.confidence),
                    "yank_stdevs": finite(event.yank_stdevs),
                    "placement": event.placement.iter().map(|&value| finite(value)).collect::<Vec<_>>(),
                    "fit": event.fit.map(|(fit_info, z_offset, z_variance)| serde_json::json!({
                        "source_xy": fit_info.source_xy, "premap_xy": fit_info.premap_xy, "placement_yaw": fit_info.placement_yaw,
                        "target_yaw": fit_info.target_yaw, "covariance": fit_info.covariance, "z_offset": z_offset, "z_variance": z_variance,
                    })),
                })
            )?;
        }
        *written = pgo.relocalization_events().len();
        if pgo.premap_version() != *version {
            *version = pgo.premap_version();
            if let (Some(poses), Some(placement)) = (pgo.premap_map_poses(), pgo.premap_placement())
            {
                let poses: Vec<[f64; 3]> = poses
                    .iter()
                    .map(|(rotation, position)| {
                        [round(position[0]), round(position[1]), round(yaw(rotation))]
                    })
                    .collect();
                let (anchors, closures) = pgo.premap_closure_report();
                writeln!(
                    out,
                    "{}",
                    serde_json::json!({
                        "kind": "poses", "t": ts,
                        "placement": [round(placement.translation[0]), round(placement.translation[1]),
                                      round(placement.translation[2]), round(yaw(&placement.rotation))],
                        "anchors": anchors,
                        "closures_kept": closures.iter().filter(|&&weight| weight > dimos_gsc_pgo::solve::gnc::KEPT_WEIGHT).count(),
                        "closures_rejected": closures.iter().filter(|&&weight| weight <= dimos_gsc_pgo::solve::gnc::KEPT_WEIGHT).count(),
                        "poses": poses,
                    })
                )?;
            }
        }
        out.flush()
    }
}

/// One keyframe-cloud record (LE): time f64, pressure f32, point count u32 (MAX = no cloud), xyz f32s.
pub(crate) fn write_keyframe(
    out: &mut impl Write,
    time: f64,
    pressure: f32,
    cloud: Option<&[[f32; 3]]>,
) -> std::io::Result<()> {
    out.write_all(&time.to_le_bytes())?;
    out.write_all(&pressure.to_le_bytes())?;
    let Some(cloud) = cloud else {
        return out.write_all(&u32::MAX.to_le_bytes());
    };
    out.write_all(&(cloud.len() as u32).to_le_bytes())?;
    let bytes: Vec<u8> = cloud
        .iter()
        .flatten()
        .flat_map(|component| component.to_le_bytes())
        .collect();
    out.write_all(&bytes)
}

/// `scan-context-offline --stream` running beside the replay (it ends when its stdin closes).
pub(crate) struct ScanContextStream {
    input: std::io::BufWriter<std::process::ChildStdin>,
    output: std::io::BufReader<std::process::ChildStdout>,
    child: std::process::Child,
}

// the replay is done with it (or its stream failed): it answers nothing more, so it is stopped and reaped, never left behind
impl Drop for ScanContextStream {
    fn drop(&mut self) {
        // one that already exited only needs reaping
        if !matches!(self.child.try_wait(), Ok(Some(_))) {
            if let Err(error) = self.child.kill() {
                eprintln!("pgo-eval: stopping scan-context-offline failed: {error}");
            }
        }
        if let Err(error) = self.child.wait() {
            eprintln!("pgo-eval: reaping scan-context-offline failed: {error}");
        }
    }
}

impl ScanContextStream {
    /// One keyframe's record in; its candidates (a candidate file's records up to a zero length) back.
    fn answer(
        &mut self,
        time: f64,
        pressure: f32,
        cloud: Option<&[[f32; 3]]>,
    ) -> std::io::Result<Vec<ClosureCandidate>> {
        use std::io::Read;
        write_keyframe(&mut self.input, time, pressure, cloud)?;
        self.input.flush()?;
        let mut candidates = Vec::new();
        loop {
            let mut length = [0u8; 4];
            self.output.read_exact(&mut length)?;
            let length = u32::from_le_bytes(length) as usize;
            if length == 0 {
                return Ok(candidates);
            }
            let mut bytes = vec![0u8; length];
            self.output.read_exact(&mut bytes)?;
            candidates.push(ClosureCandidate::decode(&bytes)?);
        }
    }
}

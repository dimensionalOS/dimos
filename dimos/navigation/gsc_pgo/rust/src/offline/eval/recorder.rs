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

//! What both replays record: loop-overlap pressures, per-keyframe timings and closures, and the `--event-dump` files;
//! and the place-recognition files: keyframe clouds out (`--keyframe-clouds`), precomputed candidates in (`--closure-candidates`).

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
}

impl Recorder {
    pub(crate) fn new(
        event_dump: Option<&std::path::Path>,
        (min_shift_m, min_turn_rad): (f64, f64),
    ) -> Result<Recorder, String> {
        let create = |suffix: &str, path: &std::path::Path| {
            std::fs::File::create(format!("{}{suffix}", path.display()))
                .map_err(|e| format!("create {suffix} dump: {e}"))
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
            loop_overlap: Vec::new(),
            scan_thread_ms: Vec::new(),
            step_waits_s: 0.0,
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
        scan_context: &dimos_scan_context::index::Config,
    ) -> Result<(), String> {
        if let Some(path) = keyframe_clouds {
            let file = std::fs::File::create(path).map_err(|e| format!("create {path:?}: {e}"))?;
            self.keyframe_clouds = Some(std::io::BufWriter::new(file));
            let config_path = format!("{}.json", path.display());
            let json = serde_json::to_string_pretty(scan_context).map_err(|e| e.to_string())?;
            std::fs::write(&config_path, json).map_err(|e| format!("write {config_path}: {e}"))?;
        }
        if let Some(path) = closure_candidates {
            let bytes = std::fs::read(path).map_err(|e| format!("read {path:?}: {e}"))?;
            self.closure_candidates =
                read_candidates(&bytes).map_err(|e| format!("parse {path:?}: {e}"))?;
            self.closure_candidates
                .sort_by(|a, b| a.query_time.total_cmp(&b.query_time));
        }
        Ok(())
    }

    /// A new keyframe: write its cloud, and hand over the candidates for it (they arrive with it, as from a module that never lags).
    fn place_recognition(&mut self, pgo: &mut GscPgo) {
        let time = pgo.key_poses().last().map_or(f64::NAN, |kp| kp.time);
        if let Some(out) = &mut self.keyframe_clouds {
            let cloud = pgo.newest_keyframe_cloud().map(|cloud| &cloud[..]);
            // the pressure GSC had when it made the keyframe, as its `pressure` output last sent it
            let pressure = pgo.look_alike_pressure() as f32;
            let written =
                dimos_scan_context::keyframe_clouds::write_keyframe(out, time, pressure, cloud);
            if let Err(e) = written {
                eprintln!("pgo-eval: writing the keyframe clouds failed: {e}");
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
        let Some((events, edges)) = &mut self.events else {
            return Ok(());
        };
        if let Some(changes) = self.heard.take_changes(pgo.key_poses()) {
            append_pose_changes(events, ts, &changes)
                .map_err(|e| format!("write event dump: {e}"))?;
        }
        let new_edges = &pgo.closure_edge_events()[self.edges_written..];
        if !new_edges.is_empty() {
            edges
                .write_all(&closure_edge_records(new_edges, pgo.key_poses()))
                .map_err(|e| format!("write edge dump: {e}"))?;
            self.edges_written += new_edges.len();
        }
        Ok(())
    }
}

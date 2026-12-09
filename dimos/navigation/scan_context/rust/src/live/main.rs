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

//! Native scan context module: each keyframe cloud GSC publishes is indexed and queried; its matches go out as closure candidates.
//!
//! A prior map (premap) comes from GSC too: at its startup and per `premap_request` it sends `premap_keyframe_count`, then
//! that many `premap_keyframe_cloud`s. This module asks at its own startup, and again on each keyframe cloud while the
//! premap has made no progress since the last ask (two modules starting together can each miss the other's first message;
//! a keyframe cloud shows GSC is up and connected). Premap queries start once every premap cloud is in; live queries never
//! wait for them.

use std::collections::BTreeMap;

use dimos_module::lcm_msgs::sensor_msgs::PointCloud2;
use dimos_module::pointcloud::extract_xyz;
use dimos_module::{native_config, run_with_transport, Input, Module, Output};
use dimos_scan_context::closure_candidate::{
    candidates_of, premap_candidates, ClosureCandidate, PREMAP,
};
use dimos_scan_context::index::{self, look_alike_cap, PremapIndex, ScanContextIndex};
use lcm_msgs::std_msgs::{Bool, Float32, Int32};
use tracing::{error, info};

/// `index::Config`'s fields (see `module.py` for their meaning).
#[native_config]
#[derive(Clone)]
pub struct Config {
    num_rings: usize,
    num_sectors: usize,
    max_range_m: f64,
    top_k: usize,
    match_threshold: f64,
    lidar_height_m: f64,
    scan_reach_share: f64,
    recent_keyframes_skipped: usize,
}

impl Config {
    fn index(&self) -> index::Config {
        index::Config {
            n_rings: self.num_rings,
            n_sectors: self.num_sectors,
            max_range_m: self.max_range_m,
            candidate_top_k: self.top_k,
            match_threshold: self.match_threshold,
            lidar_height_m: self.lidar_height_m,
            scan_reach_share: self.scan_reach_share,
            recent_keyframes_skipped: self.recent_keyframes_skipped,
        }
    }
}

/// A body-frame cloud and its data time from a stamped PointCloud2 (no points = no cloud).
fn stamped_cloud(msg: &PointCloud2) -> TimedCloud {
    // as GSC derives a keyframe's time from its stamp (`PoseWithTime::set_time`), so the times match bit for bit
    let time = msg.header.stamp.sec as f64 + msg.header.stamp.nsec as f64 / 1e9;
    match extract_xyz(msg) {
        Ok(cloud) => (time, (!cloud.is_empty()).then_some(cloud)),
        Err(e) => {
            // still a keyframe: without a cloud it only keeps the numbering
            error!(error = %e, "keyframe cloud parse failed; indexed without a cloud");
            (time, None)
        }
    }
}

/// A keyframe's data time and body-frame cloud (None: no points).
type TimedCloud = (f64, Option<Vec<[f32; 3]>>);

/// The premap as it arrives: how many clouds GSC said follow, those in so far by time, and how many were in at the last ask.
#[derive(Default)]
struct PremapArrival {
    expected: Option<usize>,
    clouds: BTreeMap<u64, TimedCloud>,
    at_last_request: Option<usize>,
}

#[derive(Module)]
#[module(setup = start)]
struct ScanContextModule {
    // one per keyframe, in order: its body-frame cloud stamped with the keyframe's time
    #[input(decode = PointCloud2::decode, handler = on_keyframe_cloud)]
    keyframe_cloud: Input<PointCloud2>,

    // GSC's loop-overlap pressure; each query's look-alike walk goes as deep as the latest one asks
    #[input(decode = Float32::decode, handler = on_pressure)]
    pressure: Input<Float32>,

    // how many premap_keyframe_cloud messages GSC sends next (0 = it has no premap)
    #[input(decode = Int32::decode, handler = on_premap_keyframe_count)]
    premap_keyframe_count: Input<Int32>,

    // each premap keyframe's place-recognition cloud in the body frame, stamped with its time
    #[input(decode = PointCloud2::decode, handler = on_premap_keyframe_cloud)]
    premap_keyframe_cloud: Input<PointCloud2>,

    // sent once at startup: GSC (re)sends its premap clouds
    #[output(encode = Bool::encode)]
    premap_request: Output<Bool>,

    // per keyframe: every match (the proposal flagged), or one record with no match; look_alikes says how many more follow
    #[output(encode = ClosureCandidate::encode)]
    closure_candidate: Output<ClosureCandidate>,

    #[config]
    config: Config,

    index: Option<ScanContextIndex>,
    /// The prior map's keyframes, once all of them are in.
    premap: Option<PremapIndex>,
    premap_arrival: PremapArrival,
    /// Until GSC said whether it has a premap and all of it is in: the live keyframes' clouds, to re-index at its ring range.
    pending_live: Vec<Option<Vec<[f32; 3]>>>,
    /// Every keyframe's time so far, index = keyframe.
    keyframe_times: Vec<f64>,
    /// The latest pressure GSC sent (0 before any, as GSC counts it).
    latest_pressure: f32,
}

impl ScanContextModule {
    async fn start(&mut self) {
        self.index = Some(ScanContextIndex::new(self.config.index()));
        // GSC sends its premap at its own startup; this covers starting after that
        self.request_premap().await;
        info!("scan context module started");
    }

    async fn on_pressure(&mut self, msg: Float32) {
        self.latest_pressure = msg.data;
    }

    /// Ask GSC for its premap (again).
    async fn request_premap(&mut self) {
        self.premap_arrival.at_last_request = Some(self.premap_arrival.clouds.len());
        if let Err(e) = self.premap_request.publish(&Bool { data: true }).await {
            error!(error = %e, "premap_request failed to publish");
        }
    }

    /// Whether premap clouds may still come: GSC has not said it has none, and not all of them are in.
    fn premap_pending(&self) -> bool {
        self.premap.is_none() && self.premap_arrival.expected != Some(0)
    }

    async fn on_premap_keyframe_count(&mut self, msg: Int32) {
        if self.premap.is_some() {
            return;
        }
        let count = usize::try_from(msg.data).unwrap_or(0);
        self.premap_arrival.expected = Some(count);
        if count == 0 {
            info!("GSC has no premap");
            self.pending_live.clear();
        }
        self.index_premap_when_complete();
    }

    async fn on_premap_keyframe_cloud(&mut self, msg: PointCloud2) {
        if self.premap.is_some() {
            return;
        }
        let (time, cloud) = stamped_cloud(&msg);
        // a resend repeats keyframes: each is kept once, by its time
        self.premap_arrival
            .clouds
            .insert(time.to_bits(), (time, cloud));
        self.index_premap_when_complete();
    }

    /// Once every premap cloud is in: index them, and the live keyframes again at the premap's ring range if theirs differs.
    fn index_premap_when_complete(&mut self) {
        let arrival = &self.premap_arrival;
        if arrival
            .expected
            .is_none_or(|n| n == 0 || arrival.clouds.len() < n)
        {
            return;
        }
        let keyframes: Vec<(f64, Option<&[[f32; 3]]>)> = arrival
            .clouds
            .values()
            .map(|(time, cloud)| (*time, cloud.as_deref()))
            .collect();
        let premap = PremapIndex::from_keyframes(PREMAP, self.config.index(), &keyframes);
        let range = premap.config().max_range_m;
        info!(keyframes = premap.len(), map = %premap.name(), ring_range_m = range, "premap indexed");
        let live_range = self.index.as_ref().map(|index| index.config().max_range_m);
        if live_range != Some(range) {
            // descriptors compare only at one ring range: the premap's
            let mut index = ScanContextIndex::new(index::Config {
                max_range_m: range,
                ..self.config.index()
            });
            for cloud in &self.pending_live {
                index.add_keyframe(cloud.as_deref());
            }
            self.index = Some(index);
        }
        self.premap = Some(premap);
        self.premap_arrival = PremapArrival::default();
        self.pending_live = Vec::new();
    }

    async fn on_keyframe_cloud(&mut self, msg: PointCloud2) {
        let (time, cloud) = stamped_cloud(&msg);
        if self.premap_pending() {
            self.pending_live.push(cloud.clone());
            // GSC is up (it sent this): ask again if nothing of the premap came since the last ask
            let arrival = &self.premap_arrival;
            if arrival.expected.is_none() || arrival.at_last_request == Some(arrival.clouds.len()) {
                self.request_premap().await;
            }
        }
        let index = self
            .index
            .get_or_insert_with(|| ScanContextIndex::new(self.config.index()));
        index.add_keyframe(cloud.as_deref());
        self.keyframe_times.push(time);
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0.0, |d| d.as_secs_f64());
        // the prior map's answer goes out as its own query (match_map = its name): proposal and look-alike walk
        let query = index.len() - 1;
        // as deep as GSC's look-alike count asks at the latest pressure; GSC flags a search whose cap went deeper
        let depth = look_alike_cap(self.config.top_k, self.latest_pressure as f64);
        let cross_map = self
            .premap
            .as_ref()
            .and_then(|premap| {
                let answer = index.query_premap_walk(query, premap)?;
                Some(premap_candidates(
                    &answer,
                    &answer.walk.matches(depth),
                    depth,
                    time,
                    |p| premap.time(p),
                    premap.name(),
                    self.config.num_sectors,
                    "scan_context",
                    now,
                ))
            })
            .unwrap_or_default();
        for candidate in cross_map {
            if let Err(e) = self.closure_candidate.publish(&candidate).await {
                error!(error = %e, "closure_candidate failed to publish");
            }
        }
        let Some(answer) = index.query_newest() else {
            return;
        };
        let times = &self.keyframe_times;
        let matches = answer.walk.matches(depth);
        for candidate in candidates_of(
            &answer,
            &matches,
            depth,
            |k| times[k],
            self.config.num_sectors,
            "scan_context",
            now,
        ) {
            if let Err(e) = self.closure_candidate.publish(&candidate).await {
                error!(error = %e, "closure_candidate failed to publish");
            }
        }
    }
}

#[tokio::main]
async fn main() {
    run_with_transport::<ScanContextModule>().await;
}

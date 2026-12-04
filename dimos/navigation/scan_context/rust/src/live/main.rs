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

use dimos_module::pointcloud::extract_xyz;
use dimos_module::{native_config, run_with_transport, Input, Module, Output};
use dimos_scan_context::closure_candidate::{candidates_of, ClosureCandidate};
use dimos_scan_context::index::{self, look_alike_cap, ScanContextIndex};
use lcm_msgs::sensor_msgs::PointCloud2;
use lcm_msgs::std_msgs::Float32;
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

#[derive(Module)]
#[module(setup = start)]
struct ScanContextModule {
    // one per keyframe, in order: its body-frame cloud stamped with the keyframe's time
    #[input(decode = PointCloud2::decode, handler = on_keyframe_cloud)]
    keyframe_cloud: Input<PointCloud2>,

    // GSC's loop-overlap pressure; each query's look-alike walk goes as deep as the latest one asks
    #[input(decode = Float32::decode, handler = on_pressure)]
    pressure: Input<Float32>,

    // per keyframe: every match (the proposal flagged), or one record with no match; look_alikes says how many more follow
    #[output(encode = ClosureCandidate::encode)]
    closure_candidate: Output<ClosureCandidate>,

    #[config]
    config: Config,

    index: Option<ScanContextIndex>,
    /// Every keyframe's time so far, index = keyframe.
    keyframe_times: Vec<f64>,
    /// The latest pressure GSC sent (0 before any, as GSC counts it).
    latest_pressure: f32,
}

impl ScanContextModule {
    async fn start(&mut self) {
        self.index = Some(ScanContextIndex::new(self.config.index()));
        info!("scan context module started");
    }

    async fn on_pressure(&mut self, msg: Float32) {
        self.latest_pressure = msg.data;
    }

    async fn on_keyframe_cloud(&mut self, msg: PointCloud2) {
        // as GSC derives a keyframe's time from its stamp (`PoseWithTime::set_time`), so the times match bit for bit
        let time = msg.header.stamp.sec as f64 + msg.header.stamp.nsec as f64 / 1e9;
        let cloud = match extract_xyz(&msg) {
            Ok(cloud) => cloud,
            Err(e) => {
                // still a keyframe: without a cloud it only keeps the numbering
                error!(error = %e, "keyframe cloud parse failed; indexed without a cloud");
                Vec::new()
            }
        };
        let index = self
            .index
            .get_or_insert_with(|| ScanContextIndex::new(self.config.index()));
        index.add_keyframe((!cloud.is_empty()).then_some(&cloud[..]));
        self.keyframe_times.push(time);
        let Some(answer) = index.query_newest() else {
            return;
        };
        let times = &self.keyframe_times;
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0.0, |d| d.as_secs_f64());
        // as deep as GSC's look-alike count asks at the latest pressure; GSC flags a search whose cap went deeper
        let depth = look_alike_cap(self.config.top_k, self.latest_pressure as f64);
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

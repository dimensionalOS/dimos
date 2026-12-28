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

//! pgo-eval's command line and its `--config` (the GscPgo config over the frame's stated odometry error estimate).

use std::path::PathBuf;

use dimos_gsc_pgo::gsc_pgo::Config as PgoConfig;
use serde::{Deserialize, Serialize};

/// `PgoConfig` (module.py defaults) plus scan arrival; `--config` JSON overlays any subset, unknown keys ignored.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct EvalConfig {
    #[serde(flatten)]
    pub(crate) pgo: PgoConfig,
    /// `--live`: once more than this many scans wait, all but the newest are dropped (the module's max_scan_queue; <= 0 = unbounded).
    pub(crate) max_scan_queue: i32,
    /// Multiplies every robot_calibration.odometry_error_estimate term; < 1 states the odometry as better than it is.
    pub(crate) odometry_error_estimate_scale: f64,
    /// The frame the odometry poses are really of when child_frame_id misnames it (e.g. "livox_frame"); empty = child frame.
    pub(crate) odom_pose_frame: String,
    /// Rayon pool size for closure search and solves (the module's `worker_threads`); 0 = every core.
    pub(crate) worker_threads: usize,
}

impl Default for EvalConfig {
    fn default() -> EvalConfig {
        EvalConfig {
            pgo: PgoConfig::default(),
            max_scan_queue: 5,
            odometry_error_estimate_scale: 1.0,
            odom_pose_frame: String::new(),
            worker_threads: 0,
        }
    }
}

pub(crate) struct Args {
    pub(crate) db: PathBuf,
    pub(crate) odom_stream: String,
    pub(crate) lidar_stream: String,
    pub(crate) config_path: Option<PathBuf>,
    pub(crate) output: PathBuf,
    /// `--event-dump <path>`: keyframes at `<path>` (as the module's dump_path), pose changes at `.closures`, edges at `.edges`.
    pub(crate) event_dump: Option<PathBuf>,
    /// `--icp-cache-record`/`--icp-cache-replay <path>`: write every closure search's cloud computations, or answer from them.
    pub(crate) icp_cache: Option<(dimos_gsc_pgo::offline::icp_cache::Mode, PathBuf)>,
    /// `--live`: scans arrive at recorded times into a max_scan_queue queue (overflow keeps newest); search/solves in background.
    pub(crate) live: bool,
    /// `--world-positions` CSV per line: time, frame id, xyz, row-major 3x3 covariance (m²), body-frame lever xyz. Lockstep only.
    pub(crate) world_positions: Option<PathBuf>,
    /// `--landmark-sightings` CSV: [publish time, sighting id,] time, id, xyz, 3x3 cov or rotvec + 6x6 cov[, inlier probability]; lockstep only.
    pub(crate) landmark_sightings: Option<PathBuf>,
    /// `--until-s <seconds>`: replay only the lidar stream's first this many seconds (a quick speed check on a crop).
    pub(crate) until_s: f64,
    /// `--start-s <seconds>`: drop the lidar stream's first this many seconds (and fixes, sightings before); keyframe 0 is the first scan after.
    pub(crate) start_s: f64,
    /// `--stationary-tail-s <s>`: after the last scan the robot stands still for s seconds (lockstep only); no finish().
    pub(crate) stationary_tail_s: f64,
    /// `--keyframe-clouds <path>`: write every keyframe's cloud there (and the scan context config at `<path>.json`) for `scan-context-offline`.
    pub(crate) keyframe_clouds: Option<PathBuf>,
    /// `--closure-candidates <path>`: the closure candidates GSC takes, a `scan-context-offline` file (none: GSC gets no candidates).
    pub(crate) closure_candidates: Option<PathBuf>,
    /// `--scan-context <scan-context-offline>`: run it `--stream` as the scan_context module, in lockstep with each keyframe.
    pub(crate) scan_context: Option<PathBuf>,
    /// `--neighbour-fits`: also write every keyframe's fit onto the one before it (diagnostics) to neighbour_fits.jsonl.
    pub(crate) neighbour_fits: bool,
    /// `--premap <db> [--premap-name <name>]`: relocalize against that prior map (the Map Editor's GSC premap streams).
    pub(crate) premap: Option<PathBuf>,
    pub(crate) premap_name: String,
}

pub(crate) fn parse_args() -> Result<Args, String> {
    let mut db = None;
    let mut odom_stream = None;
    let mut lidar_stream = None;
    let mut config_path = None;
    let mut output = None;
    let mut event_dump = None;
    let mut live = false;
    let mut world_positions = None;
    let mut landmark_sightings = None;
    let mut icp_cache = None;
    let mut until_s = f64::INFINITY;
    let mut start_s = 0.0;
    let mut stationary_tail_s = 0.0;
    let mut neighbour_fits = false;
    let mut keyframe_clouds = None;
    let mut closure_candidates = None;
    let mut scan_context = None;
    let mut premap = None;
    let mut premap_name = "v1".to_string();

    let mut args = std::env::args().skip(1);
    while let Some(flag) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("{flag} needs a value"));
        match flag.as_str() {
            "--db" => db = Some(PathBuf::from(value()?)),
            "--odom-stream" => odom_stream = Some(value()?),
            "--lidar-stream" => lidar_stream = Some(value()?),
            "--config" => config_path = Some(PathBuf::from(value()?)),
            "--output" => output = Some(PathBuf::from(value()?)),
            "--event-dump" => event_dump = Some(PathBuf::from(value()?)),
            "--live" => live = true,
            "--neighbour-fits" => neighbour_fits = true,
            "--until-s" => until_s = value()?.parse().map_err(|error| format!("{error}"))?,
            "--start-s" => start_s = value()?.parse().map_err(|error| format!("{error}"))?,
            "--stationary-tail-s" => {
                stationary_tail_s = value()?.parse().map_err(|error| format!("{error}"))?
            }
            "--keyframe-clouds" => keyframe_clouds = Some(PathBuf::from(value()?)),
            "--closure-candidates" => closure_candidates = Some(PathBuf::from(value()?)),
            "--scan-context" => scan_context = Some(PathBuf::from(value()?)),
            "--world-positions" => world_positions = Some(PathBuf::from(value()?)),
            "--landmark-sightings" => landmark_sightings = Some(PathBuf::from(value()?)),
            "--premap" => premap = Some(PathBuf::from(value()?)),
            "--premap-name" => premap_name = value()?,
            "--icp-cache-record" => {
                icp_cache = Some((
                    dimos_gsc_pgo::offline::icp_cache::Mode::Record,
                    PathBuf::from(value()?),
                ))
            }
            "--icp-cache-replay" => {
                icp_cache = Some((
                    dimos_gsc_pgo::offline::icp_cache::Mode::Replay,
                    PathBuf::from(value()?),
                ))
            }
            other => return Err(format!("unknown flag {other}")),
        }
    }

    Ok(Args {
        db: db.ok_or("--db is required")?,
        odom_stream: odom_stream.ok_or("--odom-stream is required")?,
        lidar_stream: lidar_stream.ok_or("--lidar-stream is required")?,
        config_path,
        output: output.ok_or("--output is required")?,
        event_dump,
        live,
        world_positions,
        landmark_sightings,
        icp_cache,
        until_s,
        start_s,
        stationary_tail_s,
        neighbour_fits,
        keyframe_clouds,
        closure_candidates,
        scan_context,
        premap,
        premap_name,
    })
}

/// The single frame shared by every row, or an error if the frames disagree.
pub(crate) fn unique_frame(
    frames: impl Iterator<Item = String>,
    what: &str,
) -> Result<String, String> {
    let mut seen: Vec<String> = Vec::new();
    for frame in frames {
        if !seen.contains(&frame) {
            seen.push(frame);
        }
    }
    match seen.as_slice() {
        [only] => Ok(only.clone()),
        [] => Err(format!("{what} has no rows")),
        many => Err(format!("{what} mixes frames {many:?}; expected one")),
    }
}

/// The level body frame GscPgo works in (closure search assumes level clouds); odom poses and lidar points move into it via tf.
pub(crate) const BODY_FRAME: &str = "base_link";

/// Stated odometry error estimate per odom child frame ([per sqrt m, per sqrt rad] for xy, z, yaw, tilt); None = unknown.
pub(crate) fn stated_odometry_error_estimate(odom_child_frame: &str) -> Option<[[f64; 2]; 4]> {
    match odom_child_frame {
        // livox_frame: the Mid-360 frame name Point-LIO recordings like office555 use
        "mid360_link" | "livox_frame" => {
            let defaults = PgoConfig::default();
            Some([
                [
                    defaults
                        .robot_calibration
                        .odometry_error_estimate
                        .xy_per_sqrt_m,
                    defaults
                        .robot_calibration
                        .odometry_error_estimate
                        .xy_per_sqrt_rad,
                ],
                [
                    defaults
                        .robot_calibration
                        .odometry_error_estimate
                        .z_per_sqrt_m,
                    defaults
                        .robot_calibration
                        .odometry_error_estimate
                        .z_per_sqrt_rad,
                ],
                [
                    defaults
                        .robot_calibration
                        .odometry_error_estimate
                        .yaw_per_sqrt_m,
                    defaults
                        .robot_calibration
                        .odometry_error_estimate
                        .yaw_per_sqrt_rad,
                ],
                [
                    defaults
                        .robot_calibration
                        .odometry_error_estimate
                        .tilt_per_sqrt_m,
                    defaults
                        .robot_calibration
                        .odometry_error_estimate
                        .tilt_per_sqrt_rad,
                ],
            ])
        }
        // calibrated Go2 L1 drift (Go2 leg odometry, clouds in l1_link)
        "l1_link" => Some([
            [2.948197514740707e-4, 4.787993406292453e-3],
            [2.3613682139832578e-4, 1.419763443298345e-3],
            [1.1336520957451434e-6, 9.817427149152942e-3],
            [3.837937416144e-4, 1.8328789396925035e-3],
        ]),
        _ => None,
    }
}

/// `robot_calibration.odometry_error_estimate`'s fields, [per sqrt m, per sqrt rad] for xy, z, yaw, tilt.
pub(crate) const ODOMETRY_ERROR_ESTIMATE_KEYS: [[&str; 2]; 4] = [
    ["xy_per_sqrt_m", "xy_per_sqrt_rad"],
    ["z_per_sqrt_m", "z_per_sqrt_rad"],
    ["yaw_per_sqrt_m", "yaw_per_sqrt_rad"],
    ["tilt_per_sqrt_m", "tilt_per_sqrt_rad"],
];

/// `--config` JSON over the frame's stated error estimate over the defaults, then drift terms times odometry_error_estimate_scale.
pub(crate) fn load_config(
    path: Option<&std::path::Path>,
    odom_child_frame: &str,
) -> Result<EvalConfig, String> {
    let mut overlay = match path {
        Some(path) => {
            let text =
                std::fs::read_to_string(path).map_err(|error| format!("{path:?}: {error}"))?;
            serde_json::from_str(&text).map_err(|error| format!("config {path:?}: {error}"))?
        }
        None => serde_json::Value::Object(Default::default()),
    };
    let fields = overlay
        .as_object_mut()
        .ok_or("--config must be a JSON object")?;
    // robot_calibration.odometry_error_estimate, made if absent, takes the frame's stated table for each field not given
    let calibration = fields
        .entry("robot_calibration")
        .or_insert_with(|| serde_json::Value::Object(Default::default()))
        .as_object_mut()
        .ok_or("robot_calibration must be a JSON object")?;
    let table = calibration
        .entry("odometry_error_estimate")
        .or_insert_with(|| serde_json::Value::Object(Default::default()))
        .as_object_mut()
        .ok_or("robot_calibration.odometry_error_estimate must be a JSON object")?;
    let given = ODOMETRY_ERROR_ESTIMATE_KEYS
        .iter()
        .flatten()
        .any(|key| table.contains_key(*key));
    match stated_odometry_error_estimate(odom_child_frame) {
        Some(drift) => {
            for (keys, values) in ODOMETRY_ERROR_ESTIMATE_KEYS.iter().zip(drift) {
                for (key, value) in keys.iter().zip(values) {
                    table.entry(key.to_string()).or_insert(value.into());
                }
            }
        }
        // as the module: no odometry error estimate stated anywhere, so it follows the lidar's range
        None if !given => {
            eprintln!(
                "pgo-eval: no stated odometry error estimate known for odometry child frame {odom_child_frame:?}; \
                 it follows the lidar's range (odometry_error_estimate_from_lidar_range)"
            );
            fields
                .entry("odometry_error_estimate_from_lidar_range".to_string())
                .or_insert(true.into());
        }
        None => {}
    }
    let mut config: EvalConfig =
        serde_json::from_value(overlay).map_err(|error| format!("config: {error}"))?;
    let error_estimate_scale = config.odometry_error_estimate_scale;
    let pgo_config = &mut config.pgo;
    for term in [
        &mut pgo_config
            .robot_calibration
            .odometry_error_estimate
            .xy_per_sqrt_m,
        &mut pgo_config
            .robot_calibration
            .odometry_error_estimate
            .xy_per_sqrt_rad,
        &mut pgo_config
            .robot_calibration
            .odometry_error_estimate
            .z_per_sqrt_m,
        &mut pgo_config
            .robot_calibration
            .odometry_error_estimate
            .z_per_sqrt_rad,
        &mut pgo_config
            .robot_calibration
            .odometry_error_estimate
            .yaw_per_sqrt_m,
        &mut pgo_config
            .robot_calibration
            .odometry_error_estimate
            .yaw_per_sqrt_rad,
        &mut pgo_config
            .robot_calibration
            .odometry_error_estimate
            .tilt_per_sqrt_m,
        &mut pgo_config
            .robot_calibration
            .odometry_error_estimate
            .tilt_per_sqrt_rad,
    ] {
        *term *= error_estimate_scale;
    }
    config
        .pgo
        .validate()
        .map_err(|error| format!("config: {error}"))?;
    Ok(config)
}

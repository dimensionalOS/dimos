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

//! Synthetic hours-long run (drifting odometry, truth closures), one JSON line per report; usage: long_run <hours> [overlay JSON] [--report-minutes M] [--seed S]

use std::sync::Arc;

use dimos_gsc_pgo::gsc_pgo::{CloudWithPose, Config, GscPgo, PoseWithTime};
use dimos_gsc_pgo::mat3::{self, Vec3};

/// xorshift64*'s published output multiplier (Vigna 2016).
const XORSHIFT64_STAR_MULTIPLIER: u64 = 0x2545F4914F6CDD1D;
/// Smallest uniform draw fed to Box-Muller, so ln(u) stays finite.
const SMALLEST_UNIFORM: f64 = 1e-300;
/// Default seed: the 64-bit golden-ratio constant, any nonzero value works.
const DEFAULT_SEED: u64 = 0x9E3779B97F4A7C15;
/// Spacing of the synthetic world's wall points (m).
const WALL_POINT_SPACING_M: f64 = 0.25;
/// First scan's timestamp (s), a plausible epoch time rather than zero.
const START_TIME_S: f64 = 1.0e9;
/// The synthetic robot's top turn rate (rad/s).
const MAX_TURN_RATE: f64 = 0.8;
/// Share of in-range world points one scan sees, so consecutive scans differ.
const POINT_KEEP_PROBABILITY: f64 = 0.3;
/// Farthest truth distance (m) at which a synthetic closure is made.
const CLOSURE_MAX_DISTANCE_M: f64 = 2.0;
/// Share of synthetic closures that are outliers, to exercise GNC.
const OUTLIER_PROBABILITY: f64 = 0.02;
/// Yaw noise (rad) on a synthetic closure, ICP-sized.
const CLOSURE_YAW_NOISE: f64 = 0.003;
/// Score (isotropic variance) of a synthetic closure.
const CLOSURE_SCORE: f64 = 0.01;
/// Seconds per minute, for --report-minutes.
const SECONDS_PER_MINUTE: f64 = 60.0;

/// xorshift64*, for a run that is the same on every machine.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(XORSHIFT64_STAR_MULTIPLIER) >> 11) as f64 / (1u64 << 53) as f64
    }
    fn normal(&mut self) -> f64 {
        let (magnitude_uniform, angle_uniform) = (self.next().max(SMALLEST_UNIFORM), self.next());
        (-2.0 * magnitude_uniform.ln()).sqrt() * (std::f64::consts::TAU * angle_uniform).cos()
    }
}

fn rss_mb() -> f64 {
    let pid = std::process::id().to_string();
    std::process::Command::new("ps")
        .args(["-o", "rss=", "-p", &pid])
        .output()
        .ok()
        .and_then(|output| String::from_utf8(output.stdout).ok())
        .and_then(|text| text.trim().parse::<f64>().ok())
        .map_or(f64::NAN, |kb| kb / 1024.0)
}

/// Live heap bytes (macOS malloc zones; the RSS also counts freed memory the allocator keeps); NaN elsewhere.
fn heap_mb() -> f64 {
    #[cfg(target_os = "macos")]
    {
        #[repr(C)]
        #[derive(Default)]
        struct MallocStatistics {
            blocks_in_use: u32,
            size_in_use: usize,
            max_size_in_use: usize,
            size_allocated: usize,
        }
        extern "C" {
            fn malloc_zone_statistics(zone: *mut std::ffi::c_void, stats: *mut MallocStatistics);
        }
        let mut stats = MallocStatistics::default();
        // SAFETY: a null zone asks for every zone's totals, written into `stats`
        unsafe { malloc_zone_statistics(std::ptr::null_mut(), &mut stats) };
        stats.size_in_use as f64 / (1024.0 * 1024.0)
    }
    #[cfg(not(target_os = "macos"))]
    f64::NAN
}

/// The route: corners of a few loops through a 40 m x 30 m area, driven in turn.
fn routes() -> Vec<Vec<[f64; 2]>> {
    vec![
        vec![[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [0.0, 30.0]],
        vec![
            [0.0, 0.0],
            [20.0, 0.0],
            [20.0, 30.0],
            [40.0, 30.0],
            [40.0, 15.0],
            [0.0, 15.0],
        ],
        vec![[0.0, 0.0], [0.0, 30.0], [40.0, 30.0], [40.0, 0.0]],
        vec![
            [0.0, 0.0],
            [10.0, 10.0],
            [30.0, 10.0],
            [30.0, 20.0],
            [10.0, 20.0],
            [0.0, 30.0],
            [0.0, 0.0],
        ],
    ]
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let hours: f64 = args
        .get(1)
        .and_then(|argument| argument.parse().ok())
        .expect("usage: long_run <hours> [overlay]");
    let flag = |name: &str| {
        args.iter()
            .position(|argument| argument == name)
            .and_then(|position| args.get(position + 1))
            .cloned()
    };
    let report_s = flag("--report-minutes").map_or(30.0, |minutes| minutes.parse::<f64>().unwrap())
        * SECONDS_PER_MINUTE;
    let mut rng = Rng(flag("--seed").map_or(DEFAULT_SEED, |seed| seed.parse().unwrap()));
    let mut config_json = serde_json::to_value(Config::default()).unwrap();
    if let Some(overlay) = args.get(2).filter(|argument| argument.starts_with('{')) {
        let overlay: serde_json::Value = serde_json::from_str(overlay).unwrap();
        for (key, value) in overlay.as_object().unwrap() {
            config_json[key] = value.clone();
        }
    }
    let config: Config = serde_json::from_value(config_json).unwrap();
    // the stated drift stands as the lidar range would set it
    let config = Config {
        odometry_error_estimate_from_lidar_range: false,
        ..config
    };
    let mut pgo = GscPgo::new(config.clone());
    pgo.set_wait_for_due_jobs(true);

    // the world: points on walls every 0.25 m around and through the area, binned in 5 m cells
    let mut world: std::collections::HashMap<(i64, i64), Vec<Vec3>> = Default::default();
    let mut wall = |wall_start: [f64; 2], wall_end: [f64; 2], rng: &mut Rng| {
        let length =
            ((wall_end[0] - wall_start[0]).powi(2) + (wall_end[1] - wall_start[1]).powi(2)).sqrt();
        for point_index in 0..(length / WALL_POINT_SPACING_M) as usize {
            let fraction = point_index as f64 * WALL_POINT_SPACING_M / length;
            for height_level in 0..6 {
                let wall_point = [
                    wall_start[0] + fraction * (wall_end[0] - wall_start[0]) + 0.05 * rng.normal(),
                    wall_start[1] + fraction * (wall_end[1] - wall_start[1]) + 0.05 * rng.normal(),
                    height_level as f64 * 0.4,
                ];
                world
                    .entry((
                        (wall_point[0] / 5.0).floor() as i64,
                        (wall_point[1] / 5.0).floor() as i64,
                    ))
                    .or_default()
                    .push(wall_point);
            }
        }
    };
    for (wall_start, wall_end) in [
        ([-6.0, -6.0], [46.0, -6.0]),
        ([46.0, -6.0], [46.0, 36.0]),
        ([46.0, 36.0], [-6.0, 36.0]),
        ([-6.0, 36.0], [-6.0, -6.0]),
    ] {
        wall(wall_start, wall_end, &mut rng);
    }
    for _ in 0..40 {
        let (point_x, point_y) = (rng.next() * 40.0, rng.next() * 30.0);
        let (dx, dy) = (rng.normal() * 2.0, rng.normal() * 2.0);
        wall([point_x, point_y], [point_x + dx, point_y + dy], &mut rng);
    }

    let (speed, rate) = (0.6, 10.0);
    let routes = routes();
    let (mut route, mut leg) = (0usize, 0usize);
    let mut gt = [0.0f64, 0.0, 0.0]; // x, y, yaw
    let (mut odom_xy, mut odom_yaw) = ([0.0f64, 0.0], 0.0f64);
    let mut keyframe_truth: Vec<[f64; 3]> = Vec::new();
    let mut time = START_TIME_S;
    let total_scans = (hours * 3600.0 * rate) as usize;
    let started = std::time::Instant::now();
    let mut last_report = (0.0f64, 0usize, 0usize);
    let (mut peak_rss, mut peak_heap) = (0.0f64, 0.0f64);
    for scan in 0..total_scans {
        // drive toward the next corner, turning at up to MAX_TURN_RATE
        let corner = routes[route][(leg + 1) % routes[route].len()];
        let (dx, dy) = (corner[0] - gt[0], corner[1] - gt[1]);
        if dx.hypot(dy) < 0.5 {
            leg += 1;
            if leg >= routes[route].len() {
                (route, leg) = ((route + 1) % routes.len(), 0);
            }
        }
        let want = dy.atan2(dx);
        let turn = (want - gt[2] + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
            - std::f64::consts::PI;
        let turn = turn.clamp(-MAX_TURN_RATE / rate, MAX_TURN_RATE / rate);
        let step = speed / rate;
        gt[2] += turn;
        gt[0] += step * gt[2].cos();
        gt[1] += step * gt[2].sin();
        // odometry: the same motion with a yaw bias and random walks (several times the stated estimate)
        odom_yaw += turn * (1.0 + 0.002) + 0.0005 * step.sqrt() * rng.normal();
        let forward = step * (1.0 + 0.001 * rng.normal());
        odom_xy[0] += forward * odom_yaw.cos();
        odom_xy[1] += forward * odom_yaw.sin();
        time += 1.0 / rate;

        // the scan: world points within 15 m in the body frame, jittered
        let (cos, sin) = (gt[2].cos(), gt[2].sin());
        let mut cloud = Vec::new();
        let cell = ((gt[0] / 5.0).floor() as i64, (gt[1] / 5.0).floor() as i64);
        for cx in -3..=3 {
            for cy in -3..=3 {
                for point in world.get(&(cell.0 + cx, cell.1 + cy)).into_iter().flatten() {
                    let (rx, ry) = (point[0] - gt[0], point[1] - gt[1]);
                    if rx.hypot(ry) < 15.0 && rng.next() < POINT_KEEP_PROBABILITY {
                        cloud.push([
                            (cos * rx + sin * ry + 0.01 * rng.normal()) as f32,
                            (-sin * rx + cos * ry + 0.01 * rng.normal()) as f32,
                            (point[2] - 0.5) as f32,
                        ]);
                    }
                }
            }
        }
        let mut pose = PoseWithTime::new(mat3::rot_z(odom_yaw), [odom_xy[0], odom_xy[1], 0.0]);
        pose.set_time(time as i32, ((time.fract()) * 1e9) as u32);
        if pgo.add_key_pose(&CloudWithPose {
            cloud: Some(Arc::new(cloud)),
            pose,
        }) {
            keyframe_truth.push(gt);
            let keyframe_count = pgo.key_poses().len();
            // every 10th keyframe: a closure from truth onto the nearest older keyframe that still holds its cloud
            if keyframe_count.is_multiple_of(10) && keyframe_count > 100 {
                let here = keyframe_truth[keyframe_count - 1];
                let target = (0..keyframe_count - 60)
                    .filter(|&keyframe_id| !pgo.key_poses().is_removed(keyframe_id))
                    .map(|keyframe_id| {
                        (
                            ((keyframe_truth[keyframe_id][0] - here[0])
                                .hypot(keyframe_truth[keyframe_id][1] - here[1])),
                            keyframe_id,
                        )
                    })
                    .filter(|&(distance, _)| distance < CLOSURE_MAX_DISTANCE_M)
                    .min_by(|left, right| left.partial_cmp(right).unwrap());
                if let Some((_, target)) = target {
                    // relative pose from truth (yaw only), source in the target's frame, plus ICP-sized noise
                    let (target_truth, source_truth) = (keyframe_truth[target], here);
                    let (t_yaw, s_yaw) = (target_truth[2], source_truth[2]);
                    let (cos_yaw, sin_yaw) = (t_yaw.cos(), t_yaw.sin());
                    let (rx, ry) = (
                        source_truth[0] - target_truth[0],
                        source_truth[1] - target_truth[1],
                    );
                    let outlier = rng.next() < OUTLIER_PROBABILITY;
                    let noise = if outlier { 3.0 } else { 0.02 };
                    pgo.commit_closure(
                        keyframe_count - 1,
                        target,
                        mat3::rot_z(s_yaw - t_yaw + CLOSURE_YAW_NOISE * rng.normal()),
                        [
                            cos_yaw * rx + sin_yaw * ry + noise * rng.normal(),
                            -sin_yaw * rx + cos_yaw * ry + noise * rng.normal(),
                            0.0,
                        ],
                        CLOSURE_SCORE,
                    );
                }
            }
        }
        pgo.wait_for_due_solve();
        let data_s = (scan + 1) as f64 / rate;
        if data_s - last_report.0 >= report_s || scan + 1 == total_scans {
            let rss = rss_mb();
            peak_rss = peak_rss.max(rss);
            peak_heap = peak_heap.max(heap_mb());
            let solves = &pgo.solve_records()[last_report.1..];
            let pressure = &pgo.pressure_calls()[last_report.2..];
            let stats = pgo.simplify_stats();
            let mean = |values: &mut dyn Iterator<Item = f64>| {
                let (sum, count) = values.fold((0.0, 0usize), |(sum, count), value| {
                    (sum + value, count + 1)
                });
                if count > 0 {
                    sum / count as f64
                } else {
                    f64::NAN
                }
            };
            let line = serde_json::json!({
                "hours": data_s / 3600.0,
                "keyframes": pgo.key_poses().len(),
                "nodes": stats.nodes,
                "removed": stats.removed,
                "folded_edges": stats.folded_edges,
                "solve_nodes": stats.solve_nodes,
                "solve_closures": stats.solve_closures,
                "awaiting_release": stats.awaiting_release,
                "closures": pgo.committed_closures().len(),
                "rss_mb": rss,
                "heap_mb": heap_mb(),
                "solves": solves.len(),
                "solve_mean_s": mean(&mut solves.iter().map(|solve_record| solve_record.2)),
                "solve_max_s": solves.iter().map(|solve_record| solve_record.2).fold(f64::NAN, f64::max),
                "pressure_calls": pressure.len(),
                "pressure_mean_ms": mean(&mut pressure.iter().map(|pressure_record| pressure_record.2 * 1e3)),
                "wall_s": started.elapsed().as_secs_f64(),
            });
            println!("{line}");
            last_report = (
                data_s,
                pgo.solve_records().len(),
                pgo.pressure_calls().len(),
            );
        }
    }
    pgo.finish();
    let keyframe_count = pgo.key_poses().len();
    let errors: Vec<f64> = (0..keyframe_count)
        .map(|keyframe_id| {
            let position = pgo.key_poses().position(keyframe_id);
            (position[0] - keyframe_truth[keyframe_id][0])
                .hypot(position[1] - keyframe_truth[keyframe_id][1])
        })
        .collect();
    let mut sorted = errors.clone();
    sorted.sort_by(f64::total_cmp);
    println!(
        "{}",
        serde_json::json!({
            "final": true,
            "keyframes": keyframe_count,
            "nodes": pgo.simplify_stats().nodes,
            "ate_rms_m": (errors.iter().map(|error| error * error).sum::<f64>() / keyframe_count as f64).sqrt(),
            "ate_median_m": sorted[keyframe_count / 2],
            "ate_max_m": sorted[keyframe_count - 1],
            "kept_closures": pgo.committed_closures().iter().filter(|closure| closure.gnc_weight > 0.5).count(),
            "peak_rss_mb": peak_rss,
            "peak_heap_mb": peak_heap,
            "wall_s": started.elapsed().as_secs_f64(),
        })
    );
}

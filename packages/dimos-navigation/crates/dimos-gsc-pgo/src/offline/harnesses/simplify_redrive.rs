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

//! Re-drives a run's keyframes and closures without clouds to compare graph settings; usage: simplify_redrive <run dir> <out dir> [overlay JSON]

use dimos_gsc_pgo::gsc_pgo::{CloudWithPose, Config, GscPgo, PoseWithTime};
use dimos_gsc_pgo::mat3;

/// Position of the optional config overlay in argv (after the run and out dirs).
const OVERLAY_ARG: usize = 3;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let (run, out) = (
        std::path::Path::new(&args[1]),
        std::path::Path::new(&args[2]),
    );
    let json: serde_json::Value =
        serde_json::from_slice(&std::fs::read(run.join("a.json")).unwrap()).unwrap();
    let mut config_json = json["config"]["pgo"].clone();
    if config_json.is_null() {
        config_json = json["config"].clone();
    }
    // cloud-less: a keyframe is made as soon as it is due, and the stated drift stays as the run ended with it
    config_json["auto_aggregate_cloud_size"] = 0.into();
    config_json["odometry_error_estimate_from_lidar_range"] = false.into();
    if let Some(overlay) = args
        .get(OVERLAY_ARG)
        .filter(|candidate| candidate.starts_with('{'))
    {
        let overlay: serde_json::Value = serde_json::from_str(overlay).unwrap();
        for (key, value) in overlay.as_object().unwrap() {
            config_json[key] = value.clone();
        }
    }
    let config: Config = serde_json::from_value(config_json).unwrap();
    let bytes = std::fs::read(run.join("a.kf")).unwrap();
    let values: Vec<f64> = bytes
        .as_chunks::<8>()
        .0
        .iter()
        .map(|chunk| f64::from_le_bytes(*chunk))
        .collect();
    let rows: Vec<[f64; 15]> = values.as_chunks::<15>().0.to_vec();
    // the accepted searches in landing order, paired with the committed closures (same order)
    let accepted: Vec<&serde_json::Value> = json["closure_diagnostics"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|diagnostic| diagnostic["outcome"] == "accepted")
        .collect();
    let committed = json["committed_closure_edges"].as_array().unwrap();
    assert_eq!(
        accepted.len(),
        committed.len(),
        "accepted searches vs committed closures"
    );
    let scans = json["scans_processed"].as_u64().unwrap() as usize;
    let per_keyframe = scans as f64 / rows.len() as f64;
    let started = std::time::Instant::now();
    let mut pgo = GscPgo::new(config);
    pgo.set_wait_for_due_jobs(true);
    let (mut next_closure, mut scan) = (0usize, 0usize);
    for (keyframe, row) in rows.iter().enumerate() {
        let rotation = mat3::mat_from_quat(&[row[7], row[4], row[5], row[6]]);
        let mut pose = PoseWithTime::new(rotation, [row[1], row[2], row[3]]);
        pose.set_time(row[0] as i32, (row[0].fract() * 1e9) as u32);
        let until = ((((keyframe + 1) as f64) * per_keyframe).round() as usize).max(scan + 1);
        let mut first = true;
        while scan < until {
            let made = pgo.add_key_pose(&CloudWithPose {
                cloud: None,
                pose: pose.clone(),
            });
            assert!(!first || made, "keyframe {keyframe} was not due");
            first = false;
            scan += 1;
            while next_closure < accepted.len()
                && accepted[next_closure]["scan_index_finished"]
                    .as_u64()
                    .unwrap() as usize
                    <= scan
                && committed[next_closure]["source_id"].as_u64().unwrap() as usize <= keyframe
            {
                let closure = &committed[next_closure];
                pgo.commit_closure(
                    closure["source_id"].as_u64().unwrap() as usize,
                    closure["target_id"].as_u64().unwrap() as usize,
                    serde_json::from_value(closure["rotation"].clone()).unwrap(),
                    serde_json::from_value(closure["translation"].clone()).unwrap(),
                    closure["score"].as_f64().unwrap(),
                );
                next_closure += 1;
            }
            pgo.wait_for_due_solve();
        }
    }
    assert_eq!(next_closure, committed.len(), "closures left uncommitted");
    pgo.finish();
    std::fs::create_dir_all(out).unwrap();
    let mut kf = Vec::new();
    for (keyframe, row) in rows.iter().enumerate() {
        let (rotation, position) = pgo.key_poses().global(keyframe);
        let [qw, qx, qy, qz] = mat3::quat_from_mat(&rotation);
        for value in row[..8]
            .iter()
            .chain(&[position[0], position[1], position[2], qx, qy, qz, qw])
        {
            kf.extend_from_slice(&value.to_le_bytes());
        }
    }
    std::fs::write(out.join("a.kf"), kf).unwrap();
    std::fs::write(out.join("a.kf.closures"), []).unwrap();
    let stats = pgo.simplify_stats();
    println!(
        "{}",
        serde_json::json!({
            "keyframes": rows.len(),
            "simplify": stats,
            "closures": committed.len(),
            "kept_closures": pgo.committed_closures().iter().filter(|closure| closure.gnc_weight > dimos_gsc_pgo::solve::gnc::KEPT_WEIGHT).count(),
            "solves": pgo.solve_records().len(),
            "solve_s": pgo.solve_records().iter().map(|record| record.2).sum::<f64>(),
            "wall_s": started.elapsed().as_secs_f64(),
        })
    );
}

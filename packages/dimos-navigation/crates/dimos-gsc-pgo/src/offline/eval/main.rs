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

//! pgo-eval: replay a recorded db through `GscPgo` with the live module's worker loop, then dump an eval.py-shaped JSON.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::Instant;

use dimos_gsc_pgo::gsc_pgo::{CloudWithPose, GscPgo, PoseWithTime};
use dimos_gsc_pgo::mat3;
use dimos_gsc_pgo::offline::memory2::{self, for_each_scan, read_odometry, OdomRow, Rigid};
use dimos_gsc_pgo::pointcloud;
use dimos_gsc_pgo::publish::write_keyframes;
use rusqlite::Connection;

mod args;
mod inputs;
mod output;
mod recorder;

use args::{load_config, parse_args, unique_frame, BODY_FRAME};
use inputs::{read_landmark_sightings, read_world_positions};
use output::{CommittedClosureEdge, CommonalityStats, EvalOutput, Speed};
use recorder::Recorder;

/// Latest odom sample at or before `ts` (as the module pairs scans); `cursor` only advances, so call in time order.
fn advance_latest<'a>(odoms: &'a [OdomRow], ts: f64, cursor: &mut usize) -> Option<&'a OdomRow> {
    while *cursor + 1 < odoms.len() && odoms[*cursor + 1].ts <= ts {
        *cursor += 1;
    }
    if odoms.is_empty() || odoms[*cursor].ts > ts {
        return None;
    }
    Some(&odoms[*cursor])
}

/// The stationary tail's scan spacing: the replay's mean over processed scans, else over every scan read; None under two scans.
fn tail_scan_period(
    first_ts: f64,
    last_ts: f64,
    scans_processed: usize,
    scans_read: usize,
) -> Option<f64> {
    if scans_processed > 1 {
        Some((last_ts - first_ts) / (scans_processed - 1) as f64)
    } else if scans_read > 1 {
        Some((last_ts - first_ts) / (scans_read - 1) as f64)
    } else {
        eprintln!("pgo-eval: stationary tail skipped: the recording has under two scans, so no scan period");
        None
    }
}

fn run() -> Result<(), String> {
    let args = parse_args()?;
    let connection =
        Connection::open_with_flags(&args.db, rusqlite::OpenFlags::SQLITE_OPEN_READ_ONLY)
            .map_err(|error| format!("open {:?}: {error}", args.db))?;

    let mut odoms = read_odometry(&connection, &args.odom_stream)?;
    let odom_frame = unique_frame(odoms.iter().map(|row| row.frame_id.clone()), "odom stream")?;
    let odom_child_frame = unique_frame(
        odoms.iter().map(|row| row.child_frame_id.clone()),
        "odom child",
    )?;
    let config = load_config(args.config_path.as_deref(), &odom_child_frame)?;
    let tf_tree = memory2::TfTree::read(&connection)?;
    // the body's pose in the odom child frame (odom->body = odom->child * child->body); PoseStamped (no child) is the body
    let child_to_body = if odom_child_frame.is_empty() {
        eprintln!(
            "pgo-eval: WARNING: odom payload has no child frame (PoseStamped); \
             taking its poses and the lidar clouds as already in the body frame (no tf applied)"
        );
        Rigid::identity()
    } else {
        let pose_frame = if config.odom_pose_frame.is_empty() {
            &odom_child_frame
        } else {
            &config.odom_pose_frame
        };
        tf_tree.lookup(pose_frame, BODY_FRAME).map_err(|error| {
            format!("odometry pose frame {pose_frame:?} -> {BODY_FRAME}: {error}")
        })?
    };
    for row in &mut odoms {
        if !child_to_body.is_identity() {
            row.translation = mat3::add(
                &row.translation,
                &mat3::mat_vec(&row.rotation, &child_to_body.translation),
            );
            row.rotation = mat3::mat_mul(&row.rotation, &child_to_body.rotation);
            let [qw, qx, qy, qz] = mat3::quat_from_mat(&row.rotation);
            row.quaternion_xyzw = [qx, qy, qz, qw];
        }
    }
    let [qw, qx, qy, qz] = mat3::quat_from_mat(&child_to_body.rotation);
    eprintln!(
        "pgo-eval: odom {odom_child_frame:?} (poses of {:?}) -> {BODY_FRAME} from tf: t={:?} q(xyzw)={:?}",
        if config.odom_pose_frame.is_empty() { &odom_child_frame } else { &config.odom_pose_frame },
        child_to_body.translation,
        [qx, qy, qz, qw]
    );
    // points in the lidar's frame -> body, looked up once its frame is known (the first scan)
    let mut lidar_to_body: Option<Rigid> = None;

    let odom_rows: Vec<[f64; 8]> = odoms
        .iter()
        .map(|row| {
            let [qx, qy, qz, qw] = row.quaternion_xyzw;
            [
                row.ts,
                row.translation[0],
                row.translation[1],
                row.translation[2],
                qx,
                qy,
                qz,
                qw,
            ]
        })
        .collect();

    let mut pgo_config = config.pgo.clone();
    // every finished solve's record goes next to the output unless the config's solve_log_path names a file
    if pgo_config.solve_log_path.is_empty() {
        let path = args.output.with_file_name("solve.jsonl");
        // solve lines are appended, so a previous run's file must go; a missing one is the normal case
        match std::fs::remove_file(&path) {
            Ok(()) => {}
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(error) => return Err(format!("remove {path:?}: {error}")),
        }
        pgo_config.solve_log_path = path.to_string_lossy().into_owned();
    }
    // the rayon pool ICP and the solver's factorization run on, as the module builds it (`worker_threads`)
    if let Err(error) = rayon::ThreadPoolBuilder::new()
        .num_threads(config.worker_threads)
        .thread_name(|worker_index| format!("gsc-worker-{worker_index}"))
        .build_global()
    {
        eprintln!("pgo-eval: could not cap the worker threads: {error}");
    }
    if args.closure_candidates.is_none()
        && args.scan_context.is_none()
        && args.keyframe_clouds.is_none()
        && pgo_config.closure_sources == dimos_gsc_pgo::gsc_pgo::ClosureSources::ScanContext
    {
        eprintln!("pgo-eval: no --scan-context or --closure-candidates: GSC gets no place-recognition candidates");
    }
    // a prior map: its scan context grid is this run's (`GscPgo::load_premap`), so the written config compares
    let premap = match &args.premap {
        Some(path) => {
            let premap = dimos_gsc_pgo::relocalization::load::load_premap(
                path,
                &args.premap_name,
                BODY_FRAME,
                &mut landmark_id_of,
            )?;
            if let Some(settings) = &premap.scan_context {
                pgo_config.adopt_premap_scan_context(settings);
            }
            eprintln!(
                "pgo-eval: premap {:?}: {} keyframes, {} odometry + {} loop edges, {} landmarks, scan context {:?}",
                premap.name,
                premap.keyframes.len(),
                premap.odometry_edges.len(),
                premap.loop_edges.len(),
                premap.landmarks.len(),
                premap.scan_context,
            );
            Some(premap)
        }
        None => None,
    };
    // the scan_context module's settings GSC shares (`scan-context-offline` takes the rest at the module's defaults)
    let scan_context = serde_json::json!({
        "n_rings": pgo_config.scan_context_num_rings.max(0),
        "n_sectors": pgo_config.scan_context_num_sectors.max(0),
        "candidate_top_k": pgo_config.scan_context_top_k.max(0),
        "scan_reach_share": pgo_config.scan_reach_share,
        // a match's submap must leave out the query's own scan (`GscPgo::newest_closure_target`)
        "recent_keyframes_skipped": pgo_config.target_half_range(1) + 1,
    });
    let event_thresholds = (pgo_config.event_min_shift_m, pgo_config.event_min_turn_rad);
    let deterministic = pgo_config.deterministic();
    let mut pgo = GscPgo::new(pgo_config);
    // the premap's place-recognition clouds for `scan-context-offline --premap-keyframes`
    let mut premap_keyframes = Vec::new();
    if let Some(premap) = premap {
        pgo.load_premap(premap);
        let clouds = pgo.premap_place_recognition_clouds();
        let beside_output = args.output.with_file_name("scan_context.premap");
        let paths = args
            .keyframe_clouds
            .iter()
            .map(|path| std::path::PathBuf::from(format!("{}.premap", path.display())))
            .chain(args.scan_context.is_some().then_some(beside_output));
        for path in paths {
            write_premap_keyframes(&clouds, &path)?;
            premap_keyframes.push(path);
        }
    }
    // a lockstep replay waits for a due job that has not finished (live, it lands late)
    pgo.set_wait_for_due_jobs(!args.live);
    // the ICP cache: recorded, or loaded to answer from
    let icp_cache = match &args.icp_cache {
        Some((mode, path)) => {
            let entries: std::collections::HashMap<String, Vec<f64>> =
                if *mode == dimos_gsc_pgo::offline::icp_cache::Mode::Replay {
                    let bytes =
                        std::fs::read(path).map_err(|error| format!("read {path:?}: {error}"))?;
                    dimos_gsc_pgo::offline::icp_cache::from_bytes(&bytes)
                        .map_err(|error| format!("parse {path:?}: {error}"))?
                } else {
                    Default::default()
                };
            let cache = std::sync::Arc::new(dimos_gsc_pgo::offline::icp_cache::IcpCache::new(
                *mode, entries,
            ));
            pgo.set_icp_cache(cache.clone());
            Some(cache)
        }
        None => None,
    };
    let mut cursor = 0usize;
    let mut scans_processed = 0usize;
    let mut scans_read = 0usize;
    let mut recorder = Recorder::new(args.event_dump.as_deref(), event_thresholds)?;
    recorder.premap_db = args.premap.clone();
    recorder.open_place_recognition(
        args.keyframe_clouds.as_deref(),
        args.closure_candidates.as_deref(),
        &scan_context,
    )?;
    if let Some(binary) = &args.scan_context {
        let config_path = args.output.with_file_name("scan_context.json");
        std::fs::write(&config_path, scan_context.to_string())
            .map_err(|error| format!("write {config_path:?}: {error}"))?;
        recorder.start_scan_context(binary, &config_path, premap_keyframes.last())?;
    }
    let mut last_scan: Option<(CloudWithPose, f64)> = None;
    let started = Instant::now();
    let mut lidar_frame: Option<String> = None;
    let (mut first_ts, mut last_ts) = (f64::NAN, f64::NAN);
    let live_queue = config.max_scan_queue;
    let mut scans_dropped = 0usize;
    let mut scan_latency_ms: Vec<f32> = Vec::new();
    // each scan paired with the newest odometry and brought into the body frame, as the module receives it
    let mut stream_start: Option<f64> = None;
    let mut prepare = |scan: memory2::ScanRow| -> Result<Option<(CloudWithPose, f64)>, String> {
        // `--start-s`: the robot starts this far into the recording
        if scan.ts - *stream_start.get_or_insert(scan.ts) < args.start_s {
            return Ok(None);
        }
        match &lidar_frame {
            Some(frame) if *frame != scan.frame_id => {
                return Err(format!(
                    "lidar stream mixes frames {frame:?} and {:?}; expected one",
                    scan.frame_id
                ));
            }
            Some(_) => {}
            None => {
                let to_body = if odom_child_frame.is_empty() {
                    Rigid::identity()
                } else {
                    tf_tree
                        .lookup(BODY_FRAME, &scan.frame_id)
                        .map_err(|error| format!("lidar frame -> {BODY_FRAME}: {error}"))?
                };
                let [qw, qx, qy, qz] = mat3::quat_from_mat(&to_body.rotation);
                eprintln!(
                    "pgo-eval: lidar points {:?} -> {BODY_FRAME} from tf: t={:?} q(xyzw)={:?}",
                    scan.frame_id,
                    to_body.translation,
                    [qx, qy, qz, qw]
                );
                if matches!(scan.frame_id.as_str(), "odom" | "map" | "world") {
                    eprintln!(
                        "pgo-eval: WARNING: lidar scans are in {:?}; they should be in the sensor frame, not a fixed frame like odom, map or world",
                        scan.frame_id
                    );
                }
                lidar_to_body = Some(to_body);
                lidar_frame = Some(scan.frame_id.clone());
            }
        }
        if first_ts.is_nan() {
            first_ts = scan.ts;
        }
        last_ts = scan.ts;
        scans_read += 1;
        let Some(latest) = advance_latest(&odoms, scan.ts, &mut cursor) else {
            return Ok(None);
        };
        scans_processed += 1;

        let mut cloud = scan.points;
        let to_body = lidar_to_body.as_ref().expect("set with the lidar frame");
        if !to_body.is_identity() {
            cloud = pointcloud::transform_cloud(&cloud, &to_body.rotation, &to_body.translation);
        }

        let mut pose = PoseWithTime::new(latest.rotation, latest.translation);
        let seconds = latest.ts as i32;
        let nanos = ((latest.ts - seconds as f64) * 1e9) as u32;
        pose.set_time(seconds, nanos);

        let cloud_with_pose = CloudWithPose {
            cloud: Some(Arc::new(cloud)),
            pose,
        };
        Ok(Some((cloud_with_pose, latest.ts)))
    };
    if args.live {
        // as the module: scans at recorded times, closure search on its own thread only while no scans wait
        let queue = Arc::new(std::sync::Mutex::new((
            std::collections::VecDeque::new(),
            false,
            false,
        )));
        let arrived = Arc::new(std::sync::Condvar::new());
        // fast mode, as the module: a finished solve, match, verification or zip wakes the loop
        if !deterministic {
            let (queue, arrived) = (queue.clone(), arrived.clone());
            pgo.notify_when_solved(move || {
                queue.lock().expect("queue").2 = true;
                arrived.notify_one();
            });
        }
        let wall_start = Instant::now();
        let mut feed_error = Ok(());
        std::thread::scope(|scope| -> Result<(), String> {
            scope.spawn(|| {
                let connection = match Connection::open_with_flags(
                    &args.db,
                    rusqlite::OpenFlags::SQLITE_OPEN_READ_ONLY,
                ) {
                    Ok(connection) => connection,
                    Err(error) => {
                        feed_error = Err(format!("open {:?}: {error}", args.db));
                        queue.lock().expect("queue").1 = true;
                        arrived.notify_all();
                        return;
                    }
                };
                let mut recording_start = None;
                feed_error = for_each_scan(&connection, &args.lidar_stream, args.until_s, |scan| {
                    let Some((cloud_with_pose, ts)) = prepare(scan)? else {
                        return Ok(());
                    };
                    let offset = ts - *recording_start.get_or_insert(ts);
                    if let Some(wait) = std::time::Duration::from_secs_f64(offset.max(0.0))
                        .checked_sub(wall_start.elapsed())
                    {
                        std::thread::sleep(wait);
                    }
                    let mut queued = queue.lock().expect("queue");
                    queued.0.push_back((cloud_with_pose, ts, Instant::now()));
                    if live_queue > 0 && queued.0.len() > live_queue as usize {
                        // overflow keeps only the newest scan, as the module does
                        scans_dropped += queued.0.len() - 1;
                        let newest = queued.0.pop_back();
                        queued.0.clear();
                        queued.0.extend(newest);
                    }
                    drop(queued);
                    arrived.notify_one();
                    Ok(())
                });
                queue.lock().expect("queue").1 = true;
                arrived.notify_all();
            });
            loop {
                let next = {
                    let mut queued = queue.lock().expect("queue");
                    loop {
                        if std::mem::take(&mut queued.2) {
                            break None;
                        }
                        if let Some(next) = queued.0.pop_front() {
                            break Some(next);
                        }
                        if queued.1 {
                            // a finishing job's wake takes this lock, so it is released before waiting on jobs
                            drop(queued);
                            // with a stationary tail the robot keeps running (below); without one, the old end
                            if args.stationary_tail_s <= 0.0 {
                                pgo.land_remaining_closure_search();
                            }
                            return Ok(());
                        }
                        queued = arrived.wait(queued).expect("queue");
                    }
                };
                let Some((cloud_with_pose, ts, arrived_at)) = next else {
                    // woken by finished work with no scan: it lands and the next stage starts now, not at the next keyframe
                    if pgo.step_finished_work() {
                        if let Some((_, last_ts)) = &last_scan {
                            recorder.dump(&pgo, *last_ts)?;
                        }
                    }
                    continue;
                };
                let step_started = Instant::now();
                if recorder.add_scan(&mut pgo, &cloud_with_pose, ts) {
                    // the closure search's jobs that may land do, and this keyframe's match joins the pipeline
                    pgo.step_closure_search(false);
                    recorder.keyframe_done(&mut pgo, step_started, ts, |pgo| {
                        pgo.update();
                    })?;
                }
                scan_latency_ms.push((arrived_at.elapsed().as_secs_f64() * 1e3) as f32);
                last_scan = Some((cloud_with_pose.clone(), ts));
            }
        })?;
        feed_error?;
        // live stationary tail: the last scan repeats in real time, handled as the module does, until the solve is idle
        if args.stationary_tail_s > 0.0 {
            if let (Some((last, last_scan_ts)), Some(period)) = (
                last_scan.take(),
                tail_scan_period(first_ts, last_ts, scans_processed, scans_read),
            ) {
                let tail_started = Instant::now();
                let mut repeats = 0usize;
                while (repeats as f64) * period < args.stationary_tail_s {
                    repeats += 1;
                    if let Some(wait) = std::time::Duration::from_secs_f64(repeats as f64 * period)
                        .checked_sub(tail_started.elapsed())
                    {
                        std::thread::sleep(wait);
                    }
                    let ts = last_scan_ts + repeats as f64 * period;
                    let mut scan = last.clone();
                    let seconds = ts.floor() as i32;
                    scan.pose
                        .set_time(seconds, ((ts - seconds as f64) * 1e9) as u32);
                    let step_started = Instant::now();
                    if recorder.add_scan(&mut pgo, &scan, ts) {
                        pgo.step_closure_search(false);
                        recorder.keyframe_done(&mut pgo, step_started, ts, |pgo| {
                            pgo.update();
                        })?;
                    } else if pgo.update() {
                        // as the live module: a non-keyframe scan only steps the solve, not the closure search
                        recorder.dump(&pgo, ts)?;
                    }
                    // standing still, the closure search moves only on a keyframe: idle once the solve is
                    if pgo.solve_idle() {
                        break;
                    }
                }
                eprintln!(
                    "pgo-eval: live stationary tail: {repeats} repeats of the last scan every {period:.4}s in real time ({:.1}s) until idle (cap {:.0}s)",
                    repeats as f64 * period,
                    args.stationary_tail_s
                );
            }
        }
    } else {
        // scans stream from the db one at a time, so the eval holds no more of the recording than the module would
        let fixes = match &args.world_positions {
            Some(path) => read_world_positions(path)?,
            None => Vec::new(),
        };
        let mut next_fix = 0;
        let sightings = match &args.landmark_sightings {
            Some(path) => read_landmark_sightings(path)?,
            None => Vec::new(),
        };
        let mut next_sighting = 0;
        let mut first_scan_ts: Option<f64> = None;
        for_each_scan(&connection, &args.lidar_stream, args.until_s, |scan| {
            let Some((cloud_with_pose, ts)) = prepare(scan)? else {
                return Ok(());
            };
            // a fix or sighting before the robot's first scan (`--start-s`) was never received
            let robot_start = *first_scan_ts.get_or_insert(ts);
            // the fixes up to this scan's time, as the module would have received them
            while next_fix < fixes.len() && fixes[next_fix].0 <= ts {
                let (time, frame, lever, position, covariance) = fixes[next_fix];
                next_fix += 1;
                // before the robot started (`--start-s`): never received
                if time < robot_start {
                    continue;
                }
                pgo.add_coordinate_factor(time, frame, lever, position, covariance);
            }
            while next_sighting < sightings.len() && sightings[next_sighting].0 <= ts {
                if sightings[next_sighting].2 < robot_start {
                    next_sighting += 1;
                    continue;
                }
                let (
                    _,
                    sighting,
                    time,
                    landmark,
                    rotation,
                    position,
                    information,
                    inlier_probability,
                ) = sightings[next_sighting];
                match sighting {
                    Some(sighting) => pgo.replace_landmark_factor(
                        sighting,
                        (
                            time,
                            landmark,
                            rotation,
                            position,
                            information,
                            inlier_probability,
                        ),
                    ),
                    None => pgo.add_landmark_factor(
                        time,
                        landmark,
                        rotation,
                        position,
                        information,
                        inlier_probability,
                    ),
                }
                next_sighting += 1;
            }
            last_scan = Some((cloud_with_pose.clone(), ts));
            let step_started = Instant::now();
            if !recorder.add_scan(&mut pgo, &cloud_with_pose, ts) {
                // as the module: a fix or sighting this scan reached starts a solve
                if pgo.waiting_measurement_ready() && pgo.wait_for_due_solve() {
                    recorder.dump(&pgo, ts)?;
                }
                return Ok(());
            }
            pgo.search_for_closure_pairs();
            recorder.keyframe_done(&mut pgo, step_started, ts, |pgo| {
                pgo.wait_for_due_solve();
            })?;
            Ok(())
        })?;
    }
    // stationary tail: each repeat of the last scan steps the solver as the module would; no finish(), it is shutdown-only
    let stationary = args.stationary_tail_s > 0.0;
    if stationary && !args.live {
        if let (Some((last, last_scan_ts)), Some(period)) = (
            last_scan.take(),
            tail_scan_period(first_ts, last_ts, scans_processed, scans_read),
        ) {
            let tail_scans = (args.stationary_tail_s / period).ceil() as usize;
            let mut keyframes = 0usize;
            for repeat in 1..=tail_scans {
                let ts = last_scan_ts + repeat as f64 * period;
                let mut scan = last.clone();
                let seconds = ts.floor() as i32;
                scan.pose
                    .set_time(seconds, ((ts - seconds as f64) * 1e9) as u32);
                let step_started = Instant::now();
                if recorder.add_scan(&mut pgo, &scan, ts) {
                    keyframes += 1;
                    pgo.search_for_closure_pairs();
                    recorder.keyframe_done(&mut pgo, step_started, ts, |pgo| {
                        pgo.wait_for_due_solve();
                    })?;
                } else if pgo.wait_for_due_solve() {
                    recorder.dump(&pgo, ts)?;
                }
            }
            eprintln!(
                "pgo-eval: stationary tail: {tail_scans} repeats of the last scan every {period:.4}s ({:.0}s), {keyframes} became keyframes; finish() skipped",
                args.stationary_tail_s
            );
        }
    }
    let finish_started = Instant::now();
    let replay_s = (finish_started - started).as_secs_f64();
    if !stationary {
        pgo.finish();
    }
    let finish_s = finish_started.elapsed().as_secs_f64();
    if args.landmark_sightings.is_some() {
        let ((solved, kept), inconsistent) = pgo.sighting_report();
        eprintln!(
            "pgo-eval: landmark sightings: {solved} in the newest solve, {kept} kept; left out as inconsistent: {inconsistent:?}"
        );
    }
    if pgo.premap().is_some() {
        let mut outcomes: BTreeMap<&str, usize> = BTreeMap::new();
        for event in pgo.relocalization_events() {
            *outcomes.entry(event.outcome).or_insert(0) += 1;
        }
        let (anchors, closures) = pgo.premap_closure_report();
        let kept = closures.iter().filter(|&&weight| weight > 0.5).count();
        match pgo.premap_placement() {
            Some(placement) => eprintln!(
                "pgo-eval: premap placed at data time {:.2} (x {:.3} y {:.3} z {:.3} yaw {:.2} deg now); {anchors} anchors, \
                 {kept}/{} later cross-map closures kept; cross-map outcomes {outcomes:?}",
                placement.accepted_time,
                placement.translation[0],
                placement.translation[1],
                placement.translation[2],
                placement.rotation[1][0].atan2(placement.rotation[0][0]).to_degrees(),
                closures.len()
            ),
            None => eprintln!("pgo-eval: premap never placed; cross-map outcomes {outcomes:?}"),
        }
    }
    let overshoots = pgo.overshoot_report();
    let ts = pgo.key_poses().last().map_or(0.0, |key_pose| key_pose.time);
    recorder.dump(&pgo, ts)?;
    if let Some(path) = &args.event_dump {
        write_keyframes(path, pgo.key_poses())
            .map_err(|error| format!("write keyframes: {error}"))?;
    }
    let runtime_s = started.elapsed().as_secs_f64();

    let graph: Vec<[f64; 8]> = pgo
        .key_poses()
        .iter()
        .map(|key_pose| {
            let quaternion = mat3::quat_from_mat(&key_pose.rotation_global);
            [
                key_pose.time,
                key_pose.translation_global[0],
                key_pose.translation_global[1],
                key_pose.translation_global[2],
                quaternion[1],
                quaternion[2],
                quaternion[3],
                quaternion[0],
            ]
        })
        .collect();

    let Some(lidar_frame) = lidar_frame else {
        return Err(format!(
            "lidar stream {:?} decoded no PointCloud2 rows",
            args.lidar_stream
        ));
    };
    let data_duration_s = last_ts - first_ts;
    let realtime_factor = if replay_s > 0.0 {
        data_duration_s / replay_s
    } else {
        f64::INFINITY
    };

    let mut gate_counts: BTreeMap<String, usize> = BTreeMap::new();
    for diag in pgo.closure_diagnostics() {
        *gate_counts.entry(diag.outcome.to_string()).or_insert(0) += 1;
    }
    let closure_diagnostics = pgo.closure_diagnostics().to_vec();
    let graph_error = pgo.graph_error();
    let committed_closure_edges: Vec<CommittedClosureEdge> = pgo
        .committed_closures()
        .iter()
        .map(|closure| CommittedClosureEdge::from(&closure))
        .collect();

    let (icp_cache_hits, icp_cache_misses) = match &icp_cache {
        Some(cache) => {
            if cache.mode == dimos_gsc_pgo::offline::icp_cache::Mode::Record {
                let (_, path) = args.icp_cache.as_ref().unwrap();
                std::fs::write(
                    path,
                    dimos_gsc_pgo::offline::icp_cache::to_bytes(&cache.entries()),
                )
                .map_err(|error| format!("write {path:?}: {error}"))?;
            }
            (
                cache.hits.load(std::sync::atomic::Ordering::Relaxed),
                cache.misses.load(std::sync::atomic::Ordering::Relaxed),
            )
        }
        None => (0, 0),
    };
    // lockstep waits for due solves on the keyframe thread and in `finish`; live they run on their own thread
    let replay_solve_wait_s = if args.live {
        finish_s
    } else {
        recorder
            .keyframe_gnc_ms
            .iter()
            .map(|&ms| ms as f64 / 1e3)
            .sum::<f64>()
            + finish_s
    };
    let keyframe_thread_s = recorder
        .scan_thread_ms
        .iter()
        .map(|&ms| ms as f64 / 1e3)
        .sum::<f64>();
    let speed = Speed::new(
        &pgo,
        data_duration_s,
        keyframe_thread_s,
        runtime_s,
        replay_solve_wait_s,
    );
    let (odometry_drift, odometry_drift_measured) = pgo.odometry_error_estimate_for_next_run();
    let output = EvalOutput {
        odometry_drift,
        odometry_drift_measured,
        icp_cache_hits,
        icp_cache_misses,
        db: args.db.display().to_string(),
        odom_stream: args.odom_stream.clone(),
        lidar_stream: args.lidar_stream.clone(),
        odom_frame,
        lidar_frame,
        config: serde_json::to_value(&config).unwrap_or(serde_json::Value::Null),
        keyframes: graph.len(),
        odom_rows,
        graph,
        closures: recorder.closures,
        scans_processed,
        odoms_used: odoms.len(),
        data_duration_s,
        runtime_s,
        finish_s,
        realtime_factor,
        live: args.live,
        scans_dropped,
        scan_latency_ms,
        keyframe_scan_thread_ms: recorder.keyframe_scan_thread_ms,
        keyframe_gnc_ms: recorder.keyframe_gnc_ms,
        scan_thread_ms: recorder.scan_thread_ms,
        pressure_calls: pgo.pressure_calls().to_vec(),
        job_ratios: pgo
            .job_ratios()
            .iter()
            .map(|&(kind, ratio)| (kind.to_string(), ratio))
            .collect(),
        timing_records: pgo
            .timing_records()
            .iter()
            .map(|record| record.to_json())
            .collect(),
        runtime_profile: pgo
            .runtime_profile()
            .into_iter()
            .map(|(name, ratio, jobs, coefficients)| {
                (
                    name.to_string(),
                    ratio,
                    jobs,
                    coefficients
                        .into_iter()
                        .map(|(coefficient_name, value)| (coefficient_name.to_string(), value))
                        .collect(),
                )
            })
            .collect(),
        stage_seconds: pgo
            .stage_seconds()
            .iter()
            .map(|(stage, seconds)| (stage.to_string(), *seconds))
            .collect(),
        speed,
        loop_overlap: recorder.loop_overlap,
        gate_counts,
        zip: {
            let zip_stats = pgo.zip_stats();
            [
                zip_stats.dispatched as f64,
                zip_stats.adopted as f64,
                zip_stats.superseded as f64,
                zip_stats.seconds,
                zip_stats.slowest_seconds,
            ]
        },
        commonality: {
            let (passes, committed, seconds, calls, buffers) = pgo.commonality_stats();
            CommonalityStats {
                passes,
                committed,
                seconds,
                call_seconds: calls.to_vec(),
                call_buffer: buffers.to_vec(),
            }
        },
        closure_diagnostics,
        graph_error,
        committed_closure_edges,
        keyframe_odometry: (0..pgo.key_poses().len())
            .map(|keyframe| {
                let fixed = pgo.key_poses().fixed(keyframe);
                std::array::from_fn(|component| {
                    if component < 9 {
                        fixed.rotation_local[component / 3][component % 3]
                    } else {
                        fixed.translation_local[component - 9]
                    }
                })
            })
            .collect(),
        simplify: pgo.simplify_stats(),
        closure_latency: pgo.closure_latency().to_vec(),
    };

    let json = serde_json::to_string_pretty(&output).map_err(|error| error.to_string())?;
    std::fs::write(&args.output, json)
        .map_err(|error| format!("write {:?}: {error}", args.output))?;
    // diagnostics: every keyframe fit onto the one before it, after the run (no decision reads it)
    if args.neighbour_fits {
        let path = args.output.with_file_name("neighbour_fits.jsonl");
        let mut lines = String::new();
        for keyframe in 1..pgo.key_poses().len() {
            if let Some(fit) = pgo.neighbour_fit(keyframe) {
                lines.push_str(
                    &serde_json::json!({
                        "source": fit.source, "rotation": fit.rotation, "translation": fit.translation,
                        "covariance": fit.covariance, "converged": fit.converged,
                        "source_points": fit.source_points, "target_points": fit.target_points,
                        "structure": fit.structure,
                    })
                    .to_string(),
                );
                lines.push('\n');
            }
        }
        std::fs::write(&path, lines).map_err(|error| format!("write {path:?}: {error}"))?;
    }
    // every overshoot with where it happened (deterministic mode; empty file when none)
    let overshoots_path = args.output.with_file_name("overshoots.jsonl");
    let lines: Vec<String> = pgo
        .overshoot_records()
        .iter()
        .map(|record| {
            let inputs: serde_json::Map<String, serde_json::Value> =
                record.inputs.iter().map(|(input_name, input_value)| (input_name.to_string(), serde_json::json!(input_value))).collect();
            serde_json::json!({
                "stage": record.stage, "keyframe": record.keyframe, "data_time": record.data_time, "inputs": inputs,
                "estimate_raw_scans": record.estimate_raw_scans, "hold_scans": record.hold_scans, "measured_s": record.measured_s,
                "spanned_s": record.spanned_s, "wait_s": record.wait_s,
            })
            .to_string()
        })
        .collect();
    std::fs::write(
        &overshoots_path,
        lines
            .iter()
            .map(|line| format!("{line}\n"))
            .collect::<String>(),
    )
    .map_err(|error| format!("write {overshoots_path:?}: {error}"))?;

    let speed = &output.speed;
    let parts: Vec<String> = speed
        .search_parts
        .iter()
        .map(|(part, seconds)| format!("{part} {seconds:.1}s"))
        .collect();
    eprintln!(
        "pgo-eval: keyframe thread {:.1}x real ({:.1}s measured, waits left out; scan work {:.1}s of it); closure search workers {:.1}s of jobs ({:.1}x real summed over the pools: {})",
        speed.keyframe_thread.x_real,
        speed.keyframe_thread.seconds,
        speed.scan.seconds,
        speed.search_workers.seconds,
        speed.search_workers.x_real,
        parts.join(", "),
    );
    eprintln!(
        "pgo-eval: solver thread {} solves, median {:.2}s, max {:.2}s; lag median {:.0} keyframes / {:.1}s, max {} keyframes / {:.1}s; {} overshot their estimate; this replay waited {:.1}s for solves",
        speed.solves,
        speed.solve_median_s,
        speed.solve_max_s,
        speed.lag_median_keyframes,
        speed.lag_median_s,
        speed.lag_max_keyframes,
        speed.lag_max_s,
        speed.solve_overshoots,
        speed.replay_solve_wait_s,
    );
    eprintln!(
        "pgo-eval: overshoots per LET (jobs): {}",
        overshoots
            .iter()
            .map(|(kind, jobs, over)| format!("{kind} {over} / {jobs}"))
            .collect::<Vec<_>>()
            .join(", ")
    );
    eprintln!(
        "pgo-eval: pressure: {} computations, {} overshot their estimate",
        pgo.pressure_calls().len(),
        pgo.pressure_overshoots(),
    );
    {
        let mut ms: Vec<f32> = output.scan_thread_ms.clone();
        ms.sort_by(f32::total_cmp);
        let at = |quantile: f64| {
            ms.get(((ms.len() as f64 - 1.0) * quantile).round() as usize)
                .copied()
                .unwrap_or(f32::NAN)
        };
        eprintln!(
            "pgo-eval: scan thread work per scan (waits left out): median {:.3} ms, p99 {:.3} ms, max {:.1} ms over {} scans",
            at(0.5),
            at(0.99),
            ms.last().copied().unwrap_or(f32::NAN),
            ms.len()
        );
    }
    // each LET's largest measured/estimated scans and the suggested deterministic_config to paste (diagnostics only)
    {
        let ratios: Vec<String> = output
            .runtime_profile
            .iter()
            .map(|(name, ratio, jobs, _)| format!("{name} {ratio:.2} ({jobs} jobs)"))
            .collect();
        eprintln!(
            "pgo-eval: LET measured / estimated scans, largest: {}",
            ratios.join(", ")
        );
        eprintln!(
            "pgo-eval: suggested deterministic_config: {}",
            serde_json::to_string(&pgo.suggested_deterministic_config()).unwrap_or_default()
        );
    }
    eprintln!(
        "pgo-eval: closure searches: {} overshot their estimate ({} verifications); the buffers dropped {} scan-context candidates and {} matches waiting for verification; this replay waited {:.1}s for searches",
        pgo.closure_search_overshoots(),
        pgo.verification_overshoots(),
        pgo.buffer_drops().0,
        pgo.buffer_drops().1,
        pgo.closure_search_wait_s(),
    );
    if config.pgo.solve_zip {
        let zip_stats = &output.zip;
        eprintln!("pgo-eval: zipping: {} zip solves, {} adopted, {} superseded by a full solve ({:.1} ms, slowest {:.1} ms)", zip_stats[0], zip_stats[1], zip_stats[2], 1000.0 * zip_stats[3], 1000.0 * zip_stats[4]);
    }
    if config.pgo.closure_commonality {
        let stats = &output.commonality;
        eprintln!(
            "pgo-eval: commonality: {} passes, {} loops sent to GNC ({:.1} ms)",
            stats.passes,
            stats.committed,
            1000.0 * stats.seconds,
        );
    }
    // the learned odometry error estimate (a.json odometry_drift)
    eprintln!(
        "pgo-eval: odometry error estimate for the next run {:?} (measured {:?})",
        output.odometry_drift, output.odometry_drift_measured
    );
    if let Some(range_m) = pgo.lidar_range_estimate_m() {
        eprintln!(
            "pgo-eval: lidar range estimate {range_m:.2} m -> odometry error estimate {:?} (odometry_error_estimate_from_lidar_range)",
            pgo.config_odometry_error_estimate()
        );
    }
    eprintln!(
        "pgo-eval: {} scans, {} keyframes, {} closures, {:.1}s data in {:.2}s replay wall time ({:.1}x realtime; then {:.1}s in finish) -> {:?}",
        scans_processed,
        output.keyframes,
        output.closures,
        output.data_duration_s,
        replay_s,
        output.realtime_factor,
        output.finish_s,
        args.output,
    );
    // where the time went: each stage's wall seconds, and the single ICPs run (candidates that reached ICP) and their cost
    let stages: Vec<String> = output
        .stage_seconds
        .iter()
        .map(|(stage, seconds)| format!("{stage} {seconds:.1}s"))
        .collect();
    // a candidate that ran its single ICP has its fitness set (NaN until then)
    let icps = output
        .closure_diagnostics
        .iter()
        .filter(|diagnostic| !diagnostic.icp_fitness.is_nan())
        .count();
    let icp_seconds = output.stage_seconds.get("icp").copied().unwrap_or(0.0);
    eprintln!(
        "pgo-eval: stages {}; {} ICPs at {:.0} ms each",
        stages.join(", "),
        icps,
        1000.0 * icp_seconds / icps.max(1) as f64
    );
    Ok(())
}

/// A landmark's id as `--landmark-sightings` numbers it: the tag number at the end of its name (`apriltag/21` -> 21).
fn landmark_id_of(to_id: &str) -> u64 {
    to_id
        .rsplit('/')
        .next()
        .and_then(|number| number.parse().ok())
        .unwrap_or(u64::MAX)
}

/// The premap's place-recognition clouds (body frame, aggregated) at `path`, in the keyframe-cloud format.
fn write_premap_keyframes(
    clouds: &[(
        f64,
        Option<std::sync::Arc<dimos_gsc_pgo::pointcloud::PointCloud>>,
    )],
    path: &std::path::Path,
) -> Result<(), String> {
    let mut out = std::io::BufWriter::new(
        std::fs::File::create(path).map_err(|error| format!("create {path:?}: {error}"))?,
    );
    for (time, cloud) in clouds {
        recorder::write_keyframe(
            &mut out,
            *time,
            0.0,
            cloud.as_deref().map(|cloud| &cloud[..]),
        )
        .map_err(|error| format!("write {path:?}: {error}"))?;
    }
    Ok(())
}

fn main() {
    if let Err(error) = run() {
        eprintln!("pgo-eval: {error}");
        std::process::exit(1);
    }
}

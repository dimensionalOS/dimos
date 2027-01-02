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

//! Re-solves a pgo-eval run's logged solves seeded as the run seeded them; a JSON line each (verdicts, cost, bit-for-bit match). Usage: final_cost_check <run dir> [--gnc-bent-state-handling rc4|gtsam] [--config JSON] [--no-pass-groups] [--pair-estimate] [--first K] [--last K] [--drop s:t,...] [--closure-scale F] [--odometry-variance-scale F] [--dump-final PATH]

use dimos_gsc_pgo::gsc_pgo::Config;
use dimos_gsc_pgo::mat3::{self, Mat3, Vec3};
use dimos_gsc_pgo::solve::{
    motion_variances, pass_grouped, solve, Edge, Noise, Solution, SolveConfig,
};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let run = std::path::Path::new(
        args.get(1)
            .expect("usage: final_cost_check <run dir> [options]"),
    );
    let option = |name: &str| {
        args.iter()
            .position(|arg| arg == name)
            .map(|index| args[index + 1].clone())
    };
    let json: serde_json::Value =
        serde_json::from_slice(&std::fs::read(run.join("a.json")).unwrap()).unwrap();
    let mut config: Config = serde_json::from_value(json["config"].clone()).unwrap();
    // `--config '{...}'`: fields laid over the run's config (a bisect of solve settings on the logged closures)
    if let Some(overlay) = option("--config") {
        let mut merged = json["config"].clone();
        for (key, value) in
            serde_json::from_str::<serde_json::Map<String, serde_json::Value>>(&overlay).unwrap()
        {
            merged[key] = value;
        }
        config = serde_json::from_value(merged).unwrap();
    }
    let run_bent_state = config.gnc_bent_state_handling;
    if let Some(value) = option("--gnc-bent-state-handling") {
        config.gnc_bent_state_handling =
            serde_json::from_value(serde_json::Value::String(value)).unwrap();
    }
    let (first, last): (usize, usize) = (
        option("--first").map_or(0, |text| text.parse().unwrap()),
        option("--last").map_or(usize::MAX, |text| text.parse().unwrap()),
    );
    assert!(
        !config.graph_simplify,
        "a simplified graph's solves are not rebuilt here"
    );
    let local: Vec<(Mat3, Vec3)> = json["keyframe_odometry"]
        .as_array()
        .expect("a.json has no keyframe_odometry (a run from before final_cost_check)")
        .iter()
        .map(|row| {
            let values: [f64; 12] = serde_json::from_value(row.clone()).unwrap();
            (
                std::array::from_fn(|matrix_row| {
                    std::array::from_fn(|matrix_col| values[3 * matrix_row + matrix_col])
                }),
                [values[9], values[10], values[11]],
            )
        })
        .collect();
    // `odometry_edges` at a stated odometry error estimate (the learned factor is 1: it is logged only)
    let odometry_edges = |config: &Config| -> Vec<Edge> {
        local
            .windows(2)
            .enumerate()
            .map(|(keyframe_index, pair)| {
                let back = mat3::transpose(&pair[0].0);
                let distance = mat3::norm(&mat3::sub(&pair[1].1, &pair[0].1));
                let turn = mat3::angular_distance(&pair[0].0, &pair[1].0);
                let [xy, vertical, yaw, tilt]: [f64; 4] = motion_variances(config, distance, turn);
                Edge {
                    from: keyframe_index,
                    to: keyframe_index + 1,
                    rotation: mat3::mat_mul(&back, &pair[1].0),
                    translation: mat3::mat_vec(&back, &mat3::sub(&pair[1].1, &pair[0].1)),
                    variances: [tilt, tilt, yaw, xy, xy, vertical],
                    noise: None,
                }
            })
            .collect()
    };
    // `--closure-scale F`: every closure's covariance x F (its whitening / sqrt F), to test a closure-noise size
    let closure_scale: f64 = option("--closure-scale").map_or(1.0, |text| text.parse().unwrap());
    // `--odometry-variance-scale F`: every stated odometry error term's variance times F (to test an odometry estimate offline)
    let odometry_sd_scale: f64 =
        option("--odometry-variance-scale").map_or(1.0, |text| text.parse::<f64>().unwrap().sqrt());
    let closures: Vec<Edge> = json["committed_closure_edges"]
        .as_array()
        .unwrap()
        .iter()
        .map(|edge| {
            let covariance: [[f64; 6]; 6] =
                serde_json::from_value(edge["covariance"].clone()).unwrap();
            let whitening: [[f64; 6]; 6] = serde_json::from_value(edge["whitening"].clone())
                .expect("closures logged without whitening");
            let noise = Noise {
                covariance: covariance.map(|row| row.map(|value| value * closure_scale)),
                whitening: whitening.map(|row| row.map(|value| value / closure_scale.sqrt())),
            };
            Edge::correlated(
                edge["target_id"].as_u64().unwrap() as usize,
                edge["source_id"].as_u64().unwrap() as usize,
                serde_json::from_value(edge["rotation"].clone()).unwrap(),
                serde_json::from_value(edge["translation"].clone()).unwrap(),
                noise,
            )
        })
        .collect();
    // `--drop s:t,...`: those closures (source:target) left out, to price a verdict set GNC did not pick
    let dropped: Vec<(usize, usize)> = option("--drop").map_or(Vec::new(), |list| {
        list.split(',')
            .map(|pair_text| {
                pair_text
                    .split_once(':')
                    .map(|(source, target)| (source.parse().unwrap(), target.parse().unwrap()))
                    .unwrap()
            })
            .collect()
    });
    let kept_index: Vec<bool> = closures
        .iter()
        .map(|edge| !dropped.contains(&(edge.to, edge.from)))
        .collect();
    let closures: Vec<Edge> = closures
        .into_iter()
        .zip(&kept_index)
        .filter(|(_, &kept)| kept)
        .map(|(edge, _)| edge)
        .collect();
    let half = config.target_half_range(1);
    let rho = |edge_a: &Edge, edge_b: &Edge| {
        dimos_gsc_pgo::solve::shared_scans((edge_a.from, edge_a.to), (edge_b.from, edge_b.to), half)
    };
    // `--pair-estimate`: per directly overlapping closure pair, j's residual predicted from i plus their summed variances
    if args.iter().any(|arg| arg == "--pair-estimate") {
        let last: serde_json::Value = std::fs::read_to_string(run.join("solve.jsonl"))
            .unwrap()
            .lines()
            .last()
            .map(|line| serde_json::from_str(line).unwrap())
            .unwrap();
        let stated: [[f64; 2]; 4] =
            serde_json::from_value(last["odometry_error_estimate"].clone()).unwrap();
        let mut stated_config = config.clone();
        [
            stated_config
                .robot_calibration
                .odometry_error_estimate
                .xy_per_sqrt_m,
            stated_config
                .robot_calibration
                .odometry_error_estimate
                .xy_per_sqrt_rad,
        ] = stated[0];
        [
            stated_config
                .robot_calibration
                .odometry_error_estimate
                .z_per_sqrt_m,
            stated_config
                .robot_calibration
                .odometry_error_estimate
                .z_per_sqrt_rad,
        ] = stated[1];
        [
            stated_config
                .robot_calibration
                .odometry_error_estimate
                .yaw_per_sqrt_m,
            stated_config
                .robot_calibration
                .odometry_error_estimate
                .yaw_per_sqrt_rad,
        ] = stated[2];
        [
            stated_config
                .robot_calibration
                .odometry_error_estimate
                .tilt_per_sqrt_m,
            stated_config
                .robot_calibration
                .odometry_error_estimate
                .tilt_per_sqrt_rad,
        ] = stated[3];
        let odometry = odometry_edges(&stated_config);
        let span = 2 * half;
        let between = |keyframe_a: usize, keyframe_b: usize| -> [f64; 6] {
            let mut variance_sum = [0.0; 6];
            for edge in &odometry[keyframe_a.min(keyframe_b)..keyframe_a.max(keyframe_b)] {
                for (sum, variance) in variance_sum.iter_mut().zip(edge.variances) {
                    *sum += variance;
                }
            }
            variance_sum
        };
        for first_closure_index in 0..closures.len() {
            for second_closure_index in first_closure_index + 1..closures.len() {
                let (first_closure, second_closure) = (
                    &closures[first_closure_index],
                    &closures[second_closure_index],
                );
                if first_closure.from.abs_diff(second_closure.from) > span
                    || first_closure.to.abs_diff(second_closure.to) > span
                    || first_closure.to == second_closure.to
                {
                    continue;
                }
                // closure i places its source at P(t_i) T_i; the odometry carries that to s_j; predict closure j there
                let pose = |keyframe_index: usize| local[keyframe_index];
                let (first_from_pose, first_to_pose, second_from_pose, second_to_pose) = (
                    pose(first_closure.from),
                    pose(first_closure.to),
                    pose(second_closure.from),
                    pose(second_closure.to),
                );
                let source_i = (
                    mat3::mat_mul(&first_from_pose.0, &first_closure.rotation),
                    mat3::add(
                        &first_from_pose.1,
                        &mat3::mat_vec(&first_from_pose.0, &first_closure.translation),
                    ),
                );
                let step_rotation =
                    mat3::mat_mul(&mat3::transpose(&first_to_pose.0), &second_to_pose.0);
                let step_translation = mat3::mat_vec(
                    &mat3::transpose(&first_to_pose.0),
                    &mat3::sub(&second_to_pose.1, &first_to_pose.1),
                );
                let source_j = (
                    mat3::mat_mul(&source_i.0, &step_rotation),
                    mat3::add(&source_i.1, &mat3::mat_vec(&source_i.0, &step_translation)),
                );
                let residual = dimos_gsc_pgo::solve::residuals::edge_residual(
                    second_closure,
                    (&second_from_pose.0, &second_from_pose.1),
                    (&source_j.0, &source_j.1),
                );
                let (covariance_a, covariance_b) =
                    (first_closure.covariance(), second_closure.covariance());
                let fit: Vec<Vec<f64>> = (0..6)
                    .map(|row| {
                        (0..6)
                            .map(|col| covariance_a[row][col] + covariance_b[row][col])
                            .collect()
                    })
                    .collect();
                let (source_variance, target_variance) = (
                    between(first_closure.to, second_closure.to),
                    between(first_closure.from, second_closure.from),
                );
                let odo: Vec<f64> = (0..6)
                    .map(|component| source_variance[component] + target_variance[component])
                    .collect();
                println!(
                    "{{\"i\":{first_closure_index},\"j\":{second_closure_index},\"d\":{:?},\"fit\":{:?},\"odo\":{:?},\"rho\":{}}}",
                    residual,
                    fit,
                    odo,
                    rho(first_closure, second_closure)
                );
            }
        }
        return;
    }
    // per adopted solve (1-based, as logged), the map it left: its poses, and the ride of the keyframes past them
    type AdoptedMap = (Vec<Mat3>, Vec<Vec3>, Mat3, Vec3, Vec<f64>);
    let mut adopted: Vec<AdoptedMap> = Vec::new();
    // the run's own verdicts as its adopted solves left them (each line lists the closures it changed)
    let mut run_kept: Vec<bool> = Vec::new();
    // `--heat DECAY`: adopt a solve only if jump / heat < 0.5 or > 2 (heat += jump, *= DECAY per scan), seeding from it
    let heat_decay: Option<f64> = option("--heat").map(|text| text.parse().unwrap());
    // `--heat-inverse C`: instead let a jump through only if jump x heat < C (m^2): hot takes only small jumps
    let heat_inverse: Option<f64> = option("--heat-inverse").map(|text| text.parse().unwrap());
    let (mut heat, mut heat_scan) = (0.0f64, None::<u64>);
    let (mut solves, mut reproduced, mut mismatches) = (0usize, 0usize, Vec::new());
    for (line_index, line) in std::fs::read_to_string(run.join("solve.jsonl"))
        .unwrap()
        .lines()
        .enumerate()
    {
        let row: serde_json::Value = serde_json::from_str(line).unwrap();
        let kind = if row.get("rejected_solve").is_some() {
            "rejected"
        } else if row.get("superseded_solve").is_some() {
            "superseded"
        } else {
            "adopted"
        };
        let keyframe_count = row["dispatch_keyframes"].as_u64().unwrap() as usize;
        let count = kept_index[..row["closures"].as_u64().unwrap() as usize]
            .iter()
            .filter(|&&kept| kept)
            .count();
        let seed = if heat_decay.is_some() {
            adopted.len()
        } else {
            row["seed_adopted"]
                .as_u64()
                .expect("solve.jsonl without seed_adopted") as usize
        };
        assert!(
            row["priors"].as_u64() == Some(0) && row["sightings"].as_u64() == Some(0),
            "solve {line_index} has position priors or landmark sightings, which are not logged"
        );
        let in_range = (first..=last).contains(&keyframe_count);
        // the accepted map at dispatch (`KeyFrames::global`): the seed solve's poses, newer keyframes riding its newest
        let global = |keyframe_index: usize| -> (Mat3, Vec3) {
            match seed.checked_sub(1).map(|seed_index| &adopted[seed_index]) {
                Some((rotations, positions, _, _, _)) if keyframe_index < rotations.len() => {
                    (rotations[keyframe_index], positions[keyframe_index])
                }
                Some((_, _, ride_rotation, ride_translation, _)) => (
                    mat3::mat_mul(ride_rotation, &local[keyframe_index].0),
                    mat3::add(
                        &mat3::mat_vec(ride_rotation, &local[keyframe_index].1),
                        ride_translation,
                    ),
                ),
                None => local[keyframe_index],
            }
        };
        // `dispatch_solve`: keyframe 0 pins the map, the rest start from the odometry riding its correction
        let pinned = global(0);
        let offset_rotation = mat3::mat_mul(&pinned.0, &mat3::transpose(&local[0].0));
        let offset_translation =
            mat3::sub(&pinned.1, &mat3::mat_vec(&offset_rotation, &local[0].1));
        let mut rotations = vec![pinned.0];
        let mut positions = vec![pinned.1];
        for (rotation, translation) in &local[1..keyframe_count] {
            rotations.push(mat3::mat_mul(&offset_rotation, rotation));
            positions.push(mat3::add(
                &mat3::mat_vec(&offset_rotation, translation),
                &offset_translation,
            ));
        }
        let free: Vec<bool> = (0..keyframe_count)
            .map(|keyframe_index| keyframe_index > 0)
            .collect();
        // the stated odometry error estimate at dispatch (it follows the lidar range)
        let stated: [[f64; 2]; 4] =
            serde_json::from_value(row["odometry_error_estimate"].clone()).unwrap();
        let stated = stated.map(|terms| terms.map(|term| term * odometry_sd_scale));
        [
            config
                .robot_calibration
                .odometry_error_estimate
                .xy_per_sqrt_m,
            config
                .robot_calibration
                .odometry_error_estimate
                .xy_per_sqrt_rad,
        ] = stated[0];
        [
            config
                .robot_calibration
                .odometry_error_estimate
                .z_per_sqrt_m,
            config
                .robot_calibration
                .odometry_error_estimate
                .z_per_sqrt_rad,
        ] = stated[1];
        [
            config
                .robot_calibration
                .odometry_error_estimate
                .yaw_per_sqrt_m,
            config
                .robot_calibration
                .odometry_error_estimate
                .yaw_per_sqrt_rad,
        ] = stated[2];
        [
            config
                .robot_calibration
                .odometry_error_estimate
                .tilt_per_sqrt_m,
            config
                .robot_calibration
                .odometry_error_estimate
                .tilt_per_sqrt_rad,
        ] = stated[3];
        let odometry = odometry_edges(&config);
        let solve_config = SolveConfig {
            covariance_tip: None,
            gnc_inlier_probability: config.closure_gnc_inlier_probability,
            gnc_mu_growth: config.closure_gnc_mu_growth,
            gnc_max_rounds: config.closure_gnc_max_rounds,
            gnc_relative_cost_tolerance: config.closure_gnc_relative_cost_tolerance,
            gnc_least_start_mu: config.closure_gnc_least_start_mu,
            gnc_least_previous_cost: config.closure_gnc_least_previous_cost,
            gnc_bent_state: config.gnc_bent_state_handling,
            evidence_core: config.odometry_error_estimate_evidence_core,
            learned_evidence: row["learned_evidence"].as_bool().unwrap(),
            seed_start: if config.solve_seed_from_accepted {
                (0..keyframe_count).map(global).collect()
            } else {
                Vec::new()
            },
            factorization_threads: config.solve_factorization_threads,
            lm_relative_error_tolerance: config.solve_lm_relative_error_tolerance,
            lm_max_iterations: config.solve_lm_max_iterations,
            planar: config.planar_pose_graph,
            trace_probes: config.odometry_error_estimate_trace_probes,
            yaw_min_spread_over_noise: config.world_position_yaw_min_spread_over_noise,
            // the solve's trace (GNC stop, costs) is what this harness reads
            trace: true,
        };
        let started = std::time::Instant::now();
        // `dispatch_solve`'s pass groups over the closures committed by then
        let ends: Vec<(usize, usize)> = closures[..count]
            .iter()
            .map(|edge| (edge.from, edge.to))
            .collect();
        let grouped = if args.iter().any(|arg| arg == "--no-pass-groups") {
            closures[..count].to_vec()
        } else {
            pass_grouped(&closures[..count], &ends, &config)
        };
        let solution: Solution = solve(
            &rotations,
            &positions,
            &free,
            &odometry[..keyframe_count - 1],
            &grouped,
            &solve_config,
        );
        let seconds = started.elapsed().as_secs_f64();
        // `--dump-final PATH`: last solve's poses as n x (position 3, row-major rotation 9) little-endian f64, to score offline
        if let Some(path) = option("--dump-final") {
            let bytes: Vec<u8> = solution
                .positions
                .iter()
                .zip(&solution.rotations)
                .flat_map(|(position, rotation)| {
                    position
                        .iter()
                        .chain(rotation.iter().flatten())
                        .flat_map(|value| value.to_le_bytes())
                        .collect::<Vec<u8>>()
                })
                .collect();
            std::fs::write(path, bytes).expect("--dump-final: write");
        }
        let trace = solution.trace.as_ref().unwrap();
        let verdicts: String = solution
            .closure_weights
            .iter()
            .map(|&weight| {
                if weight > dimos_gsc_pgo::solve::gnc::KEPT_WEIGHT {
                    '1'
                } else {
                    '0'
                }
            })
            .collect();
        // the run's verdicts after this solve (adopted lines only) and whether this re-solve matches the logged one
        if kind == "adopted" {
            run_kept.resize(count, false);
            for change in row["changed"].as_array().unwrap() {
                // a run index past `--drop` shifts down by the dropped closures before it
                let index = change["index"].as_u64().unwrap() as usize;
                if kept_index[index] {
                    run_kept[kept_index[..index].iter().filter(|&&kept| kept).count()] =
                        change["kept"].as_bool().unwrap();
                }
            }
        }
        let costs = |key: &str| -> Vec<Option<f64>> {
            row[key]
                .as_array()
                .unwrap()
                .iter()
                .map(|value| value.as_f64())
                .collect()
        };
        let same = |logged: Vec<Option<f64>>, ours: [f64; 3]| {
            logged
                .iter()
                .zip(ours)
                .all(|(logged_value, our_value)| match logged_value {
                    Some(logged_value) => {
                        logged_value.to_bits() == our_value.to_bits()
                            || (*logged_value == 0.0 && our_value == 0.0)
                    }
                    None => !our_value.is_finite(),
                })
        };
        let kept = solution
            .closure_weights
            .iter()
            .filter(|&&weight| weight > dimos_gsc_pgo::solve::gnc::KEPT_WEIGHT)
            .count();
        let logged_mu = row["gnc_mu"].as_f64();
        let matches = row["kept"].as_u64() == Some(kept as u64)
            && row["converged"].as_bool() == Some(solution.converged)
            && row["gnc_iterations"].as_u64() == Some(trace.gnc_iterations as u64)
            && row["gnc_stop"].as_str() == Some(trace.gnc_stop)
            && logged_mu.map_or(!trace.gnc_mu.is_finite(), |mu_value| {
                mu_value.to_bits() == trace.gnc_mu.to_bits()
            })
            && same(costs("initial_cost"), trace.initial_cost)
            && same(costs("final_cost"), trace.final_cost)
            && (kind != "adopted"
                || run_kept.iter().zip(&solution.closure_weights).all(
                    |(&logged_kept, &weight)| {
                        logged_kept == (weight > dimos_gsc_pgo::solve::gnc::KEPT_WEIGHT)
                    },
                ));
        // how far this solve moves the published pose: the newest keyframe's accepted pose at dispatch vs solved
        let tip_jump_m = mat3::norm(&mat3::sub(
            &solution.positions[keyframe_count - 1],
            &global(keyframe_count - 1).1,
        ));
        let mut heat_verdict = "";
        let let_through = match heat_decay {
            Some(decay) if kind == "adopted" => {
                let scan = row["adopted_scan"].as_u64().unwrap();
                heat *= decay.powi(heat_scan.map_or(0, |last| scan - last) as i32);
                heat_scan = Some(scan);
                let ratio = tip_jump_m / heat;
                let through = match heat_inverse {
                    Some(limit) => tip_jump_m * heat < limit,
                    None => heat == 0.0 || !(0.5..=2.0).contains(&ratio),
                };
                heat_verdict = if through { "through" } else { "held" };
                if through {
                    heat += tip_jump_m;
                }
                through
            }
            _ => kind == "adopted",
        };
        if let_through {
            // `adopt_solution`: newer keyframes ride the newest solved keyframe's correction
            let newest = &local[keyframe_count - 1];
            let ride_rotation = mat3::mat_mul(
                &solution.rotations[keyframe_count - 1],
                &mat3::transpose(&newest.0),
            );
            let ride_translation = mat3::sub(
                &solution.positions[keyframe_count - 1],
                &mat3::mat_vec(&ride_rotation, &newest.1),
            );
            adopted.push((
                solution.rotations.clone(),
                solution.positions.clone(),
                ride_rotation,
                ride_translation,
                solution.closure_weights.clone(),
            ));
            assert!(
                heat_decay.is_some() || adopted.len() as u64 == row["adopted"].as_u64().unwrap(),
                "adopted solves out of order"
            );
        }
        if !in_range {
            continue;
        }
        solves += 1;
        if matches {
            reproduced += 1;
        } else {
            mismatches.push(line_index);
        }
        // the raw chain re-anchored at keyframe 0 (pinned), against which an all-rejected solve should land
        let from_raw = (0..keyframe_count)
            .map(|keyframe_index| {
                mat3::norm(&mat3::sub(
                    &solution.positions[keyframe_index],
                    &positions[keyframe_index],
                ))
            })
            .fold(0.0, f64::max);
        // TLS objective at the solution: odometry + priors/sightings cost + Σ min(closure residual², c̄²) (whitened squared)
        let tls = trace.final_cost[0]
            + trace.final_cost[2]
            + trace
                .closure_residuals
                .iter()
                .map(|residual| residual.min(trace.cutoff))
                .sum::<f64>();
        println!(
            "{{\"line\":{line_index},\"solve\":\"{kind}\",\"keyframes\":{keyframe_count},\"closures\":{count},\"kept\":{kept},\"gnc_iterations\":{},\"gnc_stop\":\"{}\",\"converged\":{},\"initial_cost\":{:?},\"final_cost\":{:?},\"from_raw_m\":{from_raw:.3},\"s\":{seconds:.3},\"logged_s\":{},\"matches_run\":{matches},\"verdicts\":\"{verdicts}\",\"tls_objective\":{tls:?},\"cutoff\":{:?},\"tip_jump_m\":{tip_jump_m:.3},\"dispatch_scan\":{},\"adopted_scan\":{},\"heat\":{heat:.3},\"heat_verdict\":\"{heat_verdict}\",\"residuals\":{:?}}}",
            trace.gnc_iterations,
            trace.gnc_stop,
            solution.converged,
            trace.initial_cost,
            trace.final_cost,
            row["solve_s"],
            trace.cutoff,
            row["dispatch_scan"],
            row["adopted_scan"],
            trace.closure_residuals,
        );
    }
    println!(
        "{{\"summary\":true,\"gnc_bent_state_handling\":{},\"run_gnc_bent_state_handling\":{},\"solves\":{solves},\"matching_run\":{reproduced},\"mismatched_lines\":{mismatches:?}}}",
        serde_json::to_string(&config.gnc_bent_state_handling).unwrap(),
        serde_json::to_string(&run_bent_state).unwrap(),
    );
}

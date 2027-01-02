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

//! Replays a pgo-eval run's solves every `step` closures, unseeded vs seeded; usage: seeded_resolve <run dir> [step, 1]

use dimos_gsc_pgo::mat3::{self, Mat3, Vec3};
use dimos_gsc_pgo::solve::{motion_variances, solve, Edge, Solution, SolveConfig};

/// Floor on a recorded closure's score used as its variance, so a zero score can't make a singular factor.
const MIN_CLOSURE_VARIANCE: f64 = 1e-6;

struct Chain {
    previous: Option<(usize, Solution)>,
    seeded: usize,
    seconds: Vec<f64>,
    iterations: Vec<usize>,
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let run = std::path::Path::new(&args[1]);
    let step: usize = args.get(2).map_or(1, |text| text.parse().unwrap());
    let json: serde_json::Value =
        serde_json::from_slice(&std::fs::read(run.join("a.json")).unwrap()).unwrap();
    let mut config_json = json["config"]["pgo"].clone();
    if config_json.is_null() {
        config_json = json["config"].clone();
    }
    let config: dimos_gsc_pgo::gsc_pgo::Config = serde_json::from_value(config_json).unwrap();
    // a.kf: ts, raw (x y z qx qy qz qw), corrected (same), f64 each
    let bytes = std::fs::read(run.join("a.kf")).unwrap();
    let values: Vec<f64> = bytes
        .as_chunks::<8>()
        .0
        .iter()
        .map(|chunk| f64::from_le_bytes(*chunk))
        .collect();
    let poses: Vec<(Mat3, Vec3)> = values
        .as_chunks::<15>()
        .0
        .iter()
        .map(|record| {
            (
                mat3::mat_from_quat(&[record[7], record[4], record[5], record[6]]),
                [record[1], record[2], record[3]],
            )
        })
        .collect();
    let odometry: Vec<Edge> = poses
        .windows(2)
        .enumerate()
        .map(|(index, window)| {
            let back = mat3::transpose(&window[0].0);
            let [xy, z_variance, yaw, tilt] = motion_variances(
                &config,
                mat3::norm(&mat3::sub(&window[1].1, &window[0].1)),
                mat3::angular_distance(&window[0].0, &window[1].0),
            );
            Edge {
                from: index,
                to: index + 1,
                rotation: mat3::mat_mul(&back, &window[1].0),
                translation: mat3::mat_vec(&back, &mat3::sub(&window[1].1, &window[0].1)),
                variances: [tilt, tilt, yaw, xy, xy, z_variance],
                noise: None,
            }
        })
        .collect();
    let closures: Vec<Edge> = json["committed_closure_edges"]
        .as_array()
        .unwrap()
        .iter()
        .map(|edge_json| Edge {
            from: edge_json["target_id"].as_u64().unwrap() as usize,
            to: edge_json["source_id"].as_u64().unwrap() as usize,
            rotation: serde_json::from_value(edge_json["rotation"].clone()).unwrap(),
            translation: serde_json::from_value(edge_json["translation"].clone()).unwrap(),
            variances: [edge_json["score"]
                .as_f64()
                .unwrap()
                .max(MIN_CLOSURE_VARIANCE); 6],
            noise: None,
        })
        .collect();
    let mut chains: Vec<Chain> = (0..2)
        .map(|_| Chain {
            previous: None,
            seeded: 0,
            seconds: Vec::new(),
            iterations: Vec::new(),
        })
        .collect();
    let (mut kept_differs, mut worst_gap, mut final_gap) = ([0usize; 2], [0.0f64; 2], [0.0f64; 2]);
    let mut ends: Vec<usize> = (step..=closures.len()).step_by(step).collect();
    if ends.last() != Some(&closures.len()) {
        ends.push(closures.len());
    }
    for &count in &ends {
        let edges = &closures[..count];
        let keyframe_count = edges
            .iter()
            .map(|edge| edge.from.max(edge.to) + 1)
            .max()
            .unwrap_or(1)
            .max(2);
        let free: Vec<bool> = (0..keyframe_count).map(|keyframe| keyframe > 0).collect();
        let mut solutions: Vec<Solution> = Vec::new();
        for (way, chain) in chains.iter_mut().enumerate() {
            let (rotations, positions): (Vec<Mat3>, Vec<Vec3>) =
                poses[..keyframe_count].iter().copied().unzip();
            let mut seed_start = Vec::new();
            if way > 0 {
                if let Some((before, previous)) = &chain.previous {
                    // previously solved keyframes where it put them, newer ones shifted by its newest correction
                    let last = before - 1;
                    let ride_rotation =
                        mat3::mat_mul(&previous.rotations[last], &mat3::transpose(&poses[last].0));
                    let ride_translation = mat3::sub(
                        &previous.positions[last],
                        &mat3::mat_vec(&ride_rotation, &poses[last].1),
                    );
                    seed_start = (0..keyframe_count)
                        .map(|keyframe| {
                            if keyframe < *before {
                                (previous.rotations[keyframe], previous.positions[keyframe])
                            } else {
                                (
                                    mat3::mat_mul(&ride_rotation, &poses[keyframe].0),
                                    mat3::add(
                                        &mat3::mat_vec(&ride_rotation, &poses[keyframe].1),
                                        &ride_translation,
                                    ),
                                )
                            }
                        })
                        .collect();
                }
            }
            let solve_config = SolveConfig {
                covariance_tip: None,
                gnc_inlier_probability: config.closure_gnc_inlier_probability,
                gnc_mu_growth: config.closure_gnc_mu_growth,
                gnc_max_rounds: config.closure_gnc_max_rounds,
                gnc_relative_cost_tolerance: config.closure_gnc_relative_cost_tolerance,
                gnc_least_start_mu: config.closure_gnc_least_start_mu,
                gnc_least_previous_cost: config.closure_gnc_least_previous_cost,
                gnc_bent_state: config.gnc_bent_state_handling,
                evidence_core: false,
                learned_evidence: false,
                factorization_threads: 1,
                lm_relative_error_tolerance: config.solve_lm_relative_error_tolerance,
                lm_max_iterations: config.solve_lm_max_iterations,
                seed_start,
                planar: config.planar_pose_graph,
                trace_probes: config.odometry_error_estimate_trace_probes,
                yaw_min_spread_over_noise: config.world_position_yaw_min_spread_over_noise,
                // the solve's trace (GNC stop, costs) is what this harness reads
                trace: true,
            };
            let started = std::time::Instant::now();
            let solution = solve(
                &rotations,
                &positions,
                &free,
                &odometry[..keyframe_count - 1],
                edges,
                &solve_config,
            );
            chain.seconds.push(started.elapsed().as_secs_f64());
            chain.iterations.push(
                solution
                    .trace
                    .as_ref()
                    .map_or(0, |trace| trace.gnc_iterations),
            );
            solutions.push(solution);
        }
        let gaps: Vec<f64> = solutions
            .iter()
            .map(|solution| {
                (0..keyframe_count)
                    .map(|keyframe| {
                        mat3::norm(&mat3::sub(
                            &solution.positions[keyframe],
                            &solutions[0].positions[keyframe],
                        ))
                    })
                    .fold(0.0, f64::max)
            })
            .collect();
        for way in 0..2 {
            if solutions[way].closure_weights != solutions[0].closure_weights {
                kept_differs[way] += 1;
            }
            worst_gap[way] = worst_gap[way].max(gaps[way]);
            final_gap[way] = gaps[way];
        }
        let kept = |solution: &Solution| {
            solution
                .closure_weights
                .iter()
                .filter(|&&weight| weight > dimos_gsc_pgo::solve::gnc::KEPT_WEIGHT)
                .count()
        };
        println!(
            "{{\"closures\":{count},\"keyframes\":{keyframe_count},\"seconds\":[{:.4},{:.4}],\"gnc_iterations\":[{},{}],\"kept\":[{},{}],\"gap_m\":[{:.3},{:.3}],\"error\":[{:.3},{:.3}],\"converged\":[{},{}],\"seeded\":[{},{}]}}",
            chains[0].seconds.last().unwrap(),
            chains[1].seconds.last().unwrap(),
            chains[0].iterations.last().unwrap(),
            chains[1].iterations.last().unwrap(),
            kept(&solutions[0]),
            kept(&solutions[1]),
            gaps[0],
            gaps[1],
            solutions[0].error,
            solutions[1].error,
            solutions[0].converged,
            solutions[1].converged,
            solutions[0].seeded,
            solutions[1].seeded,
        );
        for (chain, solution) in chains.iter_mut().zip(solutions) {
            chain.seeded += solution.seeded as usize;
            chain.previous = Some((keyframe_count, solution));
        }
    }
    let median = |values: &[f64]| {
        let mut sorted = values.to_vec();
        sorted.sort_by(f64::total_cmp);
        sorted.get(sorted.len() / 2).copied().unwrap_or(0.0)
    };
    for (way, name) in ["odometry", "poses"].iter().enumerate() {
        let chain = &chains[way];
        let iterations: Vec<f64> = chain.iterations.iter().map(|&count| count as f64).collect();
        println!(
            "SUMMARY {name}: solves {} (seeded {}) total {:.2} s median {:.4} s max {:.3} s, GNC iterations median {} max {}, kept differs from odometry-start in {} solves, largest gap {:.3} m, final gap {:.3} m",
            chain.seconds.len(),
            chain.seeded,
            chain.seconds.iter().sum::<f64>(),
            median(&chain.seconds),
            chain.seconds.iter().copied().fold(0.0, f64::max),
            median(&iterations),
            iterations.iter().copied().fold(0.0, f64::max),
            kept_differs[way],
            worst_gap[way],
            final_gap[way],
        );
    }
}

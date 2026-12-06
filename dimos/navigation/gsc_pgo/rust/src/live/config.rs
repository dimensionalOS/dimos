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

//! The module's config: its own fields, then every `gsc_pgo::Config` field it passes through.

use dimos_gsc_pgo::gsc_pgo::Config as PgoConfig;
use dimos_module::native_config;

/// The module's own fields, then every `gsc_pgo::Config` field (passed through by `pgo()`).
macro_rules! config {
    ($($own:ident: $own_type:ty,)* ; $($pgo:ident: $pgo_type:ty,)*) => {
        #[native_config]
        #[derive(Clone)]
        pub struct Config {
            $(pub $own: $own_type,)*
            $(pub $pgo: $pgo_type,)*
        }
        impl Config {
            pub(crate) fn pgo(&self) -> PgoConfig {
                PgoConfig { $($pgo: self.$pgo.clone(),)* }
            }
        }
    };
}

config! {
    // not `frame_id`: the Python coordinator strips base-config field names
    map_frame: String,
    // the fixed frame tf poses the body in; the map -> odom_frame correction goes on tf
    odom_frame: String,
    body_frame: String,
    // keyframe dump file for offline checks ("" = none)
    dump_path: String,
    // depth of each scan queue (waiting for tf: drop the oldest; waiting for the worker: keep only the newest; <= 0 = unbounded)
    max_scan_queue: i32,
    // rayon threads for closure search and solves (0 = every core)
    worker_threads: usize,
    // a scan's tf wait warns after this long and tf warnings repeat at most this often (s)
    tf_wait_warning_interval_s: f64,
    // a prior map to relocalize against: a .db with the Map Editor's GSC premap streams ("" = none), and its map name
    premap_file: String,
    premap_name: String,
    // premap_tf_mode = relocalization_module: the fixed root frame world -> premap and world -> map hang from
    premap_world_frame: String,
    ;
    mode: dimos_gsc_pgo::gsc_pgo::Mode,
    deterministic_config: dimos_gsc_pgo::gsc_pgo::DeterministicConfig,
    overshoot_warning_interval_s: f64,
    keyframe_min_rotation_degrees: f64,
    keyframe_min_distance_meters: f64,
    closure_search_radius: f64,
    closure_icp_point_to_plane: bool,
    closure_icp_target_resolution_m: f64,
    closure_icp_early_stop: bool,
    drop_reseen_points: bool,
    auto_aggregate_cloud_size: usize,
    closure_target_extra_fraction: f64,
    closure_target_extra_keyframes: usize,
    submap_resolution: f64,
    closure_min_occupancy: i32,
    closure_yank_gate_width: f64,
    yank_slack: f64,
    closure_extension_skip_unreachable: bool,
    closure_agreement_ruler_m: f64,
    barely_fail_uncertainty_range: f64,
    barely_pass_uncertainty_range: f64,
    closure_commonality: bool,
    solve_zip: bool,
    decisive_pressure_rate: f64,
    extension_cloud_spacing: f64,
    solve_seed_from_accepted: bool,
    solve_seed_gnc_verdicts: bool,
    solve_factorization_threads: usize,
    solve_lm_relative_error_tolerance: f64,
    solve_lm_max_iterations: usize,
    fast_match_workers: usize,
    sc_buffer_size: usize,
    verification_workers: usize,
    verification_buffer_slots: usize,
    solve_speed_window_poses: usize,
    closure_icp_dump_dir: String,
    closure_extended_icp_max_keyframes: usize,
    closure_extended_icp_min_keyframes: usize,
    extension_round_landing_gap_cap: f64,
    extension_round_same_landing_score: f64,
    gnc_bent_state_handling: dimos_gsc_pgo::solve::GncBentState,
    closure_icp_max_iterations: u64,
    closure_gnc_inlier_probability: f64,
    landmark_inlier_probability: f64,
    graph_change_heat_limit_m2: f64,
    graph_change_heat_decay_per_scan: f64,
    closure_uninformative_gate: bool,
    odometry_error_estimate_from_lidar_range: bool,
    robot_calibration: dimos_gsc_pgo::gsc_pgo::RobotCalibration,
    learned_odometry_error_estimate_stiffness: f64,
    scan_context_num_rings: i32,
    scan_context_num_sectors: i32,
    scan_context_max_range_m: f64,
    scan_context_top_k: i32,
    scan_context_match_threshold: f64,
    scan_context_lidar_height_m: f64,
    scan_reach_share: f64,
    closure_likelihood_visibility: bool,
    closure_likelihood_width_samples: usize,
    learned_odometry_error_estimate_from_closures: bool,
    odometry_error_estimate_evidence_core: bool,
    odometry_error_estimate_trace_probes: usize,
    pressure_check_frequency: usize,
    soft_pressure_half_log10_hazard: f64,
    soft_pressure_decades: f64,
    graph_simplify: bool,
    graph_simplify_frontier_keyframes: usize,
    graph_simplify_pass_gap_keyframes: usize,
    graph_simplify_place_radius_m: f64,
    graph_simplify_localized_keyframes: usize,
    graph_simplify_closures_per_pair: usize,
    graph_simplify_offset_sd_m: f64,
    graph_simplify_offset_sd_rad: f64,
    graph_simplify_chain_odometry: bool,
    graph_simplify_chain_fold_max_m: f64,
    // "scan_context" (default) or "inputs_only": no place recognition, landmarks/world positions only, landmark-seeded ICP closures
    closure_sources: dimos_gsc_pgo::gsc_pgo::ClosureSources,
    // "internal" (default): scan context in process; "external": closure candidates from the closure_candidate input
    closure_candidates: dimos_gsc_pgo::gsc_pgo::ClosureCandidates,
    landmark_closure_icp: bool,
    // 2D: odometry as x, y, yaw and the solve holding z, roll, pitch at 0
    planar_pose_graph: bool,
    world_position_yaw_min_spread_over_noise: f64,
    kd_tree_leaf_points: usize,
    solve_log_path: String,
    fit_structure_diagnostics: bool,
    // loop_closure_event only once a keyframe moved past this (m, default 4 cm = the ray tracer's reform min_shift_m) or turn (rad)
    event_min_shift_m: f64,
    event_min_turn_rad: f64,
    // a loaded premap's tf: "premap_only" (map -> premap) or "relocalization_module" (world -> premap fixed, world -> map moves)
    premap_tf_mode: dimos_gsc_pgo::gsc_pgo::PremapTfMode,
    // the premap's tf frame ("" = map/<premap_name>)
    premap_frame: String,
    // the chance a premap placement is right before it is accepted (0 = closure_gnc_inlier_probability)
    relocalization_accept_probability: f64,
    // how far apart (m) the fits and tag sightings that place a premap must be (0 = the scans' mean reach)
    relocalization_separation_m: f64,
}

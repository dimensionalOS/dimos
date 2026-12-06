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

//! `Config`: every tunable of the pipeline with its defaults (module.py sends the same) and validation, plus the deterministic-mode job estimates.

/// Everything robot- and sensor-specific (the stated odometry error estimate, the lidar range tables); the rest of `Config` is the method.
#[derive(Debug, Clone, Default)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(default, deny_unknown_fields)
)]
pub struct RobotCalibration {
    pub odometry_error_estimate: OdometryErrorEstimateTable,
    pub lidar_range: crate::odometry_error_estimate::lidar_range::LidarRangeConfig,
}

/// Stated odometry drift random walk per source (sd per sqrt m travelled and per sqrt rad turned); defaults fit Mid-360 FAST-LIO, fit on recordings other than the test ones.
#[derive(Debug, Clone)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(default, deny_unknown_fields)
)]
pub struct OdometryErrorEstimateTable {
    pub xy_per_sqrt_m: f64,
    pub xy_per_sqrt_rad: f64,
    pub z_per_sqrt_m: f64,
    pub z_per_sqrt_rad: f64,
    pub yaw_per_sqrt_m: f64,
    pub yaw_per_sqrt_rad: f64,
    pub tilt_per_sqrt_m: f64,
    pub tilt_per_sqrt_rad: f64,
}

impl Default for OdometryErrorEstimateTable {
    fn default() -> OdometryErrorEstimateTable {
        OdometryErrorEstimateTable {
            xy_per_sqrt_m: 3.91e-4,
            xy_per_sqrt_rad: 6.35e-3,
            z_per_sqrt_m: 6.42e-4,
            z_per_sqrt_rad: 3.86e-3,
            yaw_per_sqrt_m: 1e-6,
            yaw_per_sqrt_rad: 8.66e-3,
            tilt_per_sqrt_m: 6.91e-4,
            tilt_per_sqrt_rad: 3.3e-3,
        }
    }
}

/// `Config::mode`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "lowercase")
)]
pub enum Mode {
    Fast,
    Deterministic,
}

/// `Config::closure_sources`: where loop closures come from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "snake_case")
)]
pub enum ClosureSources {
    /// Scan-context place recognition (else the nearest past keyframe by position), each match verified by ICP.
    ScanContext,
    /// No place recognition: landmark sightings and world positions close loops; a re-seen landmark seeds an ICP closure (`landmark_closure_icp`).
    InputsOnly,
}

/// `Config::closure_candidates`: where scan-context closure candidates come from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "snake_case")
)]
pub enum ClosureCandidates {
    /// The scan context index runs in process on every keyframe (the transition path).
    Internal,
    /// Candidates arrive (`GscPgo::add_closure_candidate`, the `closure_candidate` input); nothing is indexed here.
    External,
}

/// `Config::premap_tf_mode`: what tf a placed premap goes out on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "snake_case")
)]
pub enum PremapTfMode {
    /// map -> premap only, the premap's current placement (it moves as solves refine it).
    PremapOnly,
    /// As the relocalization module: world -> premap fixed at the first placement, world -> map takes later corrections.
    RelocalizationModule,
}

/// Commonality's R1 Jetson cost in scans (fixed, per buffer loop): the Mac p99 fit (2.923e-4, 4.542e-6) times the pressure job's Jetson/Mac ratio (2.77).
pub const COMMONALITY_JETSON_SCANS: [f64; 2] = [8.098e-4, 1.258e-5];

/// The zip solve's cost on the R1 Jetson (scans: fixed, per keyframe, per closure), fitted like the other job costs.
pub const ZIP_JETSON_SCANS: [f64; 3] = [0.0, 5.468e-3, 0.0];

/// Deterministic-mode job estimates in scans (a job holds `ceil(estimate)`, at least one); defaults are the R1 Jetson fit.
#[derive(Debug, Clone)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(default, deny_unknown_fields)
)]
pub struct DeterministicConfig {
    /// Fast match (search up to the extension): fixed, per keyframe (scan-context lookup), per point, per source point.
    pub fast_match_scans_fixed_overhead: f64,
    pub fast_match_scans_per_keyframe: f64,
    pub fast_match_scans_per_point: f64,
    pub fast_match_scans_per_source_point: f64,
    /// Worker pool width (threads) of the machine the estimates describe, so holds don't depend on where it runs; 1 = parallel fits charged one after another.
    pub parallel_fit_width: f64,
    /// Look-alike count (`ClosureSearch::look_alike_seeds`) cost per candidate scored in process (none from the input) and per same-place check.
    pub look_alike_count_scans_per_candidate: f64,
    pub look_alike_count_scans_per_place_check: f64,
    /// Verification (extension): fixed at start, and per round plus per point of that round's source cloud and target.
    pub verification_scans_fixed_overhead: f64,
    pub verification_scans_per_round: f64,
    pub verification_scans_per_round_point: f64,
    /// Solve: scale * keyframes^keyframe_power * (1 + closures)^closure_power * (1 + rejected)^rejected_power * (1 + GNC rounds)^rounds_power (`solve_estimate_scans`).
    pub solve_scans_scale: f64,
    pub solve_keyframe_power: f64,
    pub solve_closure_power: f64,
    pub solve_rejected_power: f64,
    /// Power on (1 + GNC rounds): warm-started rounds cost less than linearly (fit by `fit_timing.py`; 1 = every round a full solve).
    pub solve_rounds_power: f64,
    /// A solve with no closures (only landmark sightings or world positions): closure_free_scale * keyframes^closure_free_power.
    pub solve_closure_free_scans_scale: f64,
    pub solve_closure_free_keyframe_power: f64,
    /// The merge (`schedule::adoption`): preparing the adoption's new graph version, per keyframe.
    pub merge_scans_per_keyframe: f64,
    /// The loop-overlap pressure: fixed, per keyframe and per committed closure.
    pub pressure_scans_fixed_overhead: f64,
    pub pressure_scans_per_keyframe: f64,
    pub pressure_scans_per_closure: f64,
    /// Commonality: fixed and per buffer loop; it runs inline so holds nothing, but its measured/estimated ratio still goes into the runtime profile.
    pub commonality_scans_fixed_overhead: f64,
    pub commonality_scans_per_buffer_loop: f64,
    /// Zip solve (`solve::zip`): fixed overhead.
    pub zip_scans_fixed_overhead: f64,
    /// Zip solve: per keyframe in its solve (the window and the held ends of closures outside it).
    pub zip_scans_per_keyframe: f64,
    /// Zip solve: per closure it is handed.
    pub zip_scans_per_closure: f64,
}

impl Default for DeterministicConfig {
    fn default() -> DeterministicConfig {
        // R1 Jetson fit (gsc_stable_0.0.3 fast mode, MLS + raytracer load), max over nine maps; solve powers from the Mac fit
        DeterministicConfig {
            fast_match_scans_fixed_overhead: 1.3885433563125162,
            fast_match_scans_per_keyframe: 1.448251991030438e-07,
            fast_match_scans_per_point: 7.970467536600849e-05,
            fast_match_scans_per_source_point: 0.00019838511484150277,
            // not measured on the Jetson (Mac-only refit): fits charged one after another, as the Jetson fit measured them
            parallel_fit_width: 1.0,
            // not measured on the Jetson (Mac-only refit): no charge, the hold the fast match had before
            look_alike_count_scans_per_candidate: 0.0,
            look_alike_count_scans_per_place_check: 0.0,
            verification_scans_fixed_overhead: 5.036066465159226,
            verification_scans_per_round: 0.7489339387672495,
            verification_scans_per_round_point: 6.563647896724165e-05,
            solve_scans_scale: 9.097483642429608e-05,
            solve_keyframe_power: 2.017,
            solve_closure_power: -0.215,
            solve_rejected_power: 0.558,
            solve_rounds_power: 1.0,
            // Mac zero-closure fit (3.585e-5 n^1.651) times the closure model's 18.4x margin; the closure model overstates closure-free solves (105 s vs 1.4 s)
            solve_closure_free_scans_scale: 6.606e-4,
            solve_closure_free_keyframe_power: 1.651,
            merge_scans_per_keyframe: 3.0032671115943386e-07,
            pressure_scans_fixed_overhead: 0.0007777038336858567,
            pressure_scans_per_keyframe: 8.708997476399469e-06,
            pressure_scans_per_closure: 1.2578234731596874e-05,
            commonality_scans_fixed_overhead: COMMONALITY_JETSON_SCANS[0],
            commonality_scans_per_buffer_loop: COMMONALITY_JETSON_SCANS[1],
            zip_scans_fixed_overhead: ZIP_JETSON_SCANS[0],
            zip_scans_per_keyframe: ZIP_JETSON_SCANS[1],
            zip_scans_per_closure: ZIP_JETSON_SCANS[2],
        }
    }
}

impl Config {
    /// Threads one fit job's parallel fits get: `parallel_fit_width` split evenly over the fit jobs that can run at once, at least one.
    pub fn fit_job_width(&self) -> f64 {
        let jobs = (self.fast_match_workers + self.verification_workers).max(1) as f64;
        (self.deterministic_config.parallel_fit_width / jobs).max(1.0)
    }
    /// Whether every LET job is held to its estimate (`Mode::Deterministic`).
    pub fn deterministic(&self) -> bool {
        self.mode == Mode::Deterministic
    }
}

/// Tunable configuration for the PGO core.
#[derive(Debug, Clone)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(default)
)]
pub struct Config {
    /// `deterministic` (default): every LET job is held to its estimate so replays match on any machine; `fast`: no holds, prints a fitted config.
    pub mode: Mode,
    /// The deterministic mode's estimates, every coefficient in scans (the exponents unitless).
    pub deterministic_config: DeterministicConfig,
    /// Overshoot warnings (log only) at most once per this many seconds of data.
    pub overshoot_warning_interval_s: f64,
    /// A scan becomes a keyframe after turning this (degrees) or moving `keyframe_min_distance_meters`; smaller = more keyframes, a bigger graph and more closure searches.
    pub keyframe_min_rotation_degrees: f64,
    pub keyframe_min_distance_meters: f64,
    /// How far apart (m) two keyframes can be and still be one place (candidate search, same-place test, pressure); about a corridor's width indoors.
    pub closure_search_radius: f64,
    /// Point-to-plane closure ICP (false = point-to-point).
    pub closure_icp_point_to_plane: bool,
    /// Single-scan ICP target voxel size (m; 0 = full target), a compute budget: coarser = faster ICP but a wider closure covariance (0.15 m = 5.2 cm floor sd).
    pub closure_icp_target_resolution_m: f64,
    /// Stop single-scan ICP early (a reject) once its fitness can no longer get under the gate (`connection_fit::FitnessGate`).
    pub closure_icp_early_stop: bool,
    /// Drop points a scan re-sends from the previous scan (e.g. Go2 L1 republishing) from keyframe clouds (`keyframes::reseen`).
    pub drop_reseen_points: bool,
    /// Min voxelized points a keyframe cloud gathers before a due keyframe is made (0 = its own scan): enough to pin six dof, so sparse lidars aggregate scans.
    pub auto_aggregate_cloud_size: usize,
    /// Target submap half range = ceil(clouds x (1 + extra_fraction)) + extra_keyframes (`Config::target_half_range`).
    pub closure_target_extra_fraction: f64,
    pub closure_target_extra_keyframes: usize,
    pub submap_resolution: f64,
    /// Min occupied scan-context cells for a scan to be told apart from other places (0 = off); open ground or one wall fills few.
    pub closure_min_occupancy: i32,
    /// k (> 0) in the yank gate's confidence 1 - exp(-yank_stdevs^2 / 2k^2): 1 when covariances are as stated, > 1 if they are believed too small.
    pub closure_yank_gate_width: f64,
    /// How many times the stated odometry error estimate the true drift may be, for the yank gate only; higher passes more loops, 1 = trust it.
    pub yank_slack: f64,
    /// Skip extending a candidate whose bar a full stack could not reach at its single scan's evidence per keyframe.
    pub closure_extension_skip_unreachable: bool,
    /// How far apart (m) two fits of one place can land and still agree: sqrt(0.15), 0.0.6's ICP pairing distance.
    pub closure_agreement_ruler_m: f64,
    /// Evidence/bar ratios: >= barely_pass (> 1) accepts a single scan without extending, <= barely_fail (< 1) rejects it, between extends (`UncertaintyRange`).
    pub barely_fail_uncertainty_range: f64,
    pub barely_pass_uncertainty_range: f64,
    /// Judge the last scan reach's loops as one hypothesis, so ones the yank gate rejects alone reach GNC when they agree; turn off if compute-limited.
    pub closure_commonality: bool,
    /// Fast path (`solve::zip`): a small loop's stretch is re-solved on its own as soon as it is committed, de-drifting the map before the next full solve lands.
    pub solve_zip: bool,
    /// Pressure stretches the uncertainty range's narrowing by 1 / (1 - pressure)^this; 1 = odds-like, 0 = pressure does not matter.
    pub decisive_pressure_rate: f64,
    /// Odometry distance between extension source clouds as a fraction of scan reach: they share most of their view yet each adds structure.
    pub extension_cloud_spacing: f64,
    /// Seed a solve from the accepted graph when it already fits every closure GNC would weigh; otherwise from the odometry.
    pub solve_seed_from_accepted: bool,
    /// GNC starts from the newest adopted solve's verdicts (rejected closures start out).
    pub solve_seed_gnc_verdicts: bool,
    /// Threads per sparse factorization (1 = sequential); parallel faer was slower (a huge_l1 solve went 11.5 s -> 69 s).
    pub solve_factorization_threads: usize,
    /// LM stops once a step lowers the cost by no more than this x (cost + 1), as GTSAM and 0.0.6 (a tighter stop ran 1,339 iterations per call on huge_l1).
    pub solve_lm_relative_error_tolerance: f64,
    /// LM iteration limit per call (0.0.6's 100); without it huge_l1 solves took up to 197 s instead of 2.9 s.
    pub solve_lm_max_iterations: usize,
    /// Closure search workers and buffers (`schedule::closure_search`): workers = threads spare beside scan and solve; a full buffer drops its worst.
    pub fast_match_workers: usize,
    pub sc_buffer_size: usize,
    pub verification_workers: usize,
    pub verification_buffer_slots: usize,
    /// Recent speed (diagnostics only) is the median over this many newest steps between distinct odometry poses.
    pub solve_speed_window_poses: usize,
    /// When set, each candidate ICP writes `<dir>/<source>_<target>.icp` (clouds as ICP got them, then its result; see `dump_icp`).
    pub closure_icp_dump_dir: String,
    /// Max source clouds an uncertain candidate's extension fits, one more per round (0 = off); a compute budget, past it a candidate is decided at once.
    pub closure_extended_icp_max_keyframes: usize,
    /// Least source clouds an extended candidate is budgeted (the single scan plus one); raise to always extend further.
    pub closure_extended_icp_min_keyframes: usize,
    /// Extension rounds: gap between consecutive rounds' placements, in same-place rulers (m), counted at most this; a fit that failed counts as it.
    pub extension_round_landing_gap_cap: f64,
    /// Evidence (yank units) a round adds when it lands where the last did, times 1 - gap^2; higher trusts repeat landings more.
    pub extension_round_same_landing_score: f64,
    /// How the solve undoes GNC's looser-round bend: "rc4" warm-starts rounds and keeps the lower cost vs a from-start final solve; "gtsam" restarts every round.
    pub gnc_bent_state_handling: crate::solve::GncBentState,
    /// Closure ICP iteration cap per fit, a compute budget the deterministic job estimates cover.
    pub closure_icp_max_iterations: u64,
    /// Chance GNC keeps a closure whose error is as its covariance states (also sets Huber, PCM and same-place cutoffs); 0.95 is 0.0.6's, GTSAM's is 0.99.
    pub closure_gnc_inlier_probability: f64,
    /// Prior chance a landmark sighting is real, for one whose sender leaves `inlier_probability` unset (GNC cutoff, consistency check).
    pub landmark_inlier_probability: f64,
    /// Graph change heat (`schedule::heat`): a solve moving the pose by jump m publishes only while jump x heat < this (m^2); hand-picked on huge_l1.
    pub graph_change_heat_limit_m2: f64,
    /// Heat's multiplier every scan (how fast it cools).
    pub graph_change_heat_decay_per_scan: f64,
    /// False: no closure is rejected as uninformative (graph surer of its two ends than ICP).
    pub closure_uninformative_gate: bool,
    /// Everything robot- and sensor-specific (`RobotCalibration`).
    pub robot_calibration: RobotCalibration,
    /// Follow the lidar range (`robot_calibration.lidar_range`) for the odometry error estimate, replacing the stated one on each update.
    pub odometry_error_estimate_from_lidar_range: bool,
    /// How many closed loops' evidence the stated estimate counts as (0 = closures alone, infinite = never learn); prior sd of ln estimate = sqrt(2 / this).
    pub learned_odometry_error_estimate_stiffness: f64,
    /// Scan context grid (Kim & Kim 2018's 20 rings x 60 sectors; max range 0 = auto from `scan_reach_share`); a sector is the yaw error the fit must converge from.
    pub scan_context_num_rings: i32,
    pub scan_context_num_sectors: i32,
    pub scan_context_max_range_m: f64,
    /// Ring-key neighbours scored on the full descriptor per keyframe: linear compute vs how far down a true match may rank.
    pub scan_context_top_k: i32,
    /// Cosine distance (0..2) under which descriptors match (Kim & Kim's 0.4); loose, since the fit and gates reject false ones.
    pub scan_context_match_threshold: f64,
    /// Added to body-frame z so ground cells are positive (0 = empty cell): at least the sensor's height above the lowest structure.
    pub scan_context_lidar_height_m: f64,
    /// A scan's reach is the planar range holding this share of its points: all but stray far returns (glass, rain, sky).
    pub scan_reach_share: f64,
    /// Score only source points a target scan could see (`connection_fit::likelihood_ratio`).
    pub closure_likelihood_visibility: bool,
    /// Points per cloud sampled to measure the likelihood's width (> 0): compute is linear in it, median error ~1.25 / sqrt(this) (~6% at 500).
    pub closure_likelihood_width_samples: usize,
    /// Estimate the odometry noise variances from kept closures (`learned_odometry_error_estimate`); logged only, nothing uses them.
    pub learned_odometry_error_estimate_from_closures: bool,
    /// Noise learner reads only kept closures that agree pairwise around raw-odometry cycles (the PCM core).
    pub odometry_error_estimate_evidence_core: bool,
    /// Random probes estimating that evidence's trace (Hutchinson): error ~ sqrt(2 / this), compute linear in it.
    pub odometry_error_estimate_trace_probes: usize,
    /// Recompute loop-overlap pressure every this-many-th scan (0 = never), only if the graph changed: how many scans it may lag.
    pub pressure_check_frequency: usize,
    /// Display-only `soft_pressure`: 50% where log10 loop hazard is this, 0% `soft_pressure_decades` decades below.
    pub soft_pressure_half_log10_hazard: f64,
    pub soft_pressure_decades: f64,
    /// Reduced pose graph for long runs (`graph_simplify`): keyframes revisiting a mapped, localized place ride a kept one.
    pub graph_simplify: bool,
    /// The newest this many keyframes are never simplified (each is decided once it is this far behind the newest).
    pub graph_simplify_frontier_keyframes: usize,
    /// A keyframe revisits a place only if the kept keyframe there is at least this many keyframes older (an older pass).
    pub graph_simplify_pass_gap_keyframes: usize,
    /// A keyframe may ride a keyframe kept on an older pass within this distance (m).
    pub graph_simplify_place_radius_m: f64,
    /// ...only when a closure the newest solve kept has an end within this many keyframes of it.
    pub graph_simplify_localized_keyframes: usize,
    /// Closures per node pair that go to the solve (the rest keep their last verdict); 0 = all.
    pub graph_simplify_closures_per_pair: usize,
    /// A removed keyframe's frozen offset sd from its node (m, rad), added to edges through it so the adopted graph isn't taken as exact.
    pub graph_simplify_offset_sd_m: f64,
    pub graph_simplify_offset_sd_rad: f64,
    /// Odometry folds between consecutive kept keyframes (true), or follows the nodes removed keyframes ride (false).
    pub graph_simplify_chain_odometry: bool,
    /// ...folding at most this many metres between kept keyframes; past it the walk rides the current place's node.
    pub graph_simplify_chain_fold_max_m: f64,
    /// `scan_context` (default): scan-context proposals; `inputs_only`: none, only landmark sightings and world positions (`ClosureSources`).
    pub closure_sources: ClosureSources,
    /// `internal` (default): scan context in process; `external`: from the `closure_candidate` input (`ClosureCandidates`).
    pub closure_candidates: ClosureCandidates,
    /// A loaded premap's tf (`PremapTfMode`).
    pub premap_tf_mode: PremapTfMode,
    /// The premap's tf frame ("" = `map/<premap name>`).
    pub premap_frame: String,
    /// The chance a premap placement is right before acceptance (0 = `closure_gnc_inlier_probability`): agreement cutoff and wrong-chance bar.
    pub relocalization_accept_probability: f64,
    /// How far apart (m) the agreeing fits and tag sightings that place a premap must be (0 = the scans' mean reach).
    pub relocalization_separation_m: f64,
    /// With `inputs_only`: a landmark re-seen on a later visit proposes an ICP closure between its two sighting keyframes.
    pub landmark_closure_icp: bool,
    /// 2D: odometry as x, y, yaw (cloud levelled), and the solve holds every keyframe's z, roll and pitch at 0.
    pub planar_pose_graph: bool,
    /// A world-position frame's yaw is fitted only once the points' spread sd passes this x their noise sd; lower fits from closer points.
    pub world_position_yaw_min_spread_over_noise: f64,
    /// Max points per k-d tree leaf: a speed knob only (nearest neighbours are exact at any size).
    pub kd_tree_leaf_points: usize,
    /// When set, one JSON line per finished solve (adopted, rejected or superseded) is appended to this file (debugging solves).
    pub solve_log_path: String,
    /// Record each closure fit's structure (occupied cells, residual correlogram) in the diagnostics; costs time, for studying point-error correlation.
    pub fit_structure_diagnostics: bool,
    /// A loop_closure_event goes out once a keyframe moved past this (m) or `event_min_turn_rad`; 4 cm = the ray tracer's reform min_shift_m.
    pub event_min_shift_m: f64,
    pub event_min_turn_rad: f64,
}

impl Config {
    /// The scan context index this config runs in process (and a `scan_context` module or offline run must match).
    pub fn scan_context(&self) -> dimos_scan_context::index::Config {
        dimos_scan_context::index::Config {
            n_rings: self.scan_context_num_rings.max(0) as usize,
            n_sectors: self.scan_context_num_sectors.max(0) as usize,
            max_range_m: self.scan_context_max_range_m,
            candidate_top_k: self.scan_context_top_k.max(0) as usize,
            match_threshold: self.scan_context_match_threshold,
            lidar_height_m: self.scan_context_lidar_height_m,
            scan_reach_share: self.scan_reach_share,
            // a match's submap must leave out the query's own scan (`GscPgo::newest_closure_target`)
            recent_keyframes_skipped: self.target_half_range(1) + 1,
        }
    }
    pub fn target_half_range(&self, clouds: usize) -> usize {
        (clouds.max(1) as f64 * (1.0 + self.closure_target_extra_fraction.max(0.0))).ceil() as usize
            + self.closure_target_extra_keyframes
    }
    /// An error naming the first setting out of its allowed range; the negated comparisons reject NaN too.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    pub fn validate(&self) -> Result<(), String> {
        if self.odometry_error_estimate_from_lidar_range {
            self.robot_calibration.lidar_range.validate()?;
        }
        if !(self.closure_yank_gate_width > 0.0) {
            return Err(format!(
                "closure_yank_gate_width must be > 0 (got {})",
                self.closure_yank_gate_width
            ));
        }
        if self.closure_likelihood_width_samples == 0 {
            return Err("closure_likelihood_width_samples must be > 0".to_string());
        }
        if !(self.relocalization_separation_m >= 0.0) {
            return Err(format!(
                "relocalization_separation_m must be >= 0, 0 = the scans' mean reach (got {})",
                self.relocalization_separation_m
            ));
        }
        let accept = self.relocalization_accept_probability;
        if !(0.0..1.0).contains(&accept) {
            return Err(format!(
                "relocalization_accept_probability must be in [0, 1), 0 = closure_gnc_inlier_probability (got {accept})"
            ));
        }
        if !(self.scan_reach_share > 0.0 && self.scan_reach_share <= 1.0) {
            return Err(format!(
                "scan_reach_share must be in (0, 1] (got {})",
                self.scan_reach_share
            ));
        }
        if !(self.barely_fail_uncertainty_range < 1.0) {
            return Err(format!(
                "barely_fail_uncertainty_range must be < 1 (got {})",
                self.barely_fail_uncertainty_range
            ));
        }
        if !(self.barely_pass_uncertainty_range > 1.0) {
            return Err(format!(
                "barely_pass_uncertainty_range must be > 1 (got {})",
                self.barely_pass_uncertainty_range
            ));
        }
        let estimates = [
            (
                "fast_match_scans_fixed_overhead",
                self.deterministic_config.fast_match_scans_fixed_overhead,
            ),
            (
                "fast_match_scans_per_keyframe",
                self.deterministic_config.fast_match_scans_per_keyframe,
            ),
            (
                "fast_match_scans_per_point",
                self.deterministic_config.fast_match_scans_per_point,
            ),
            (
                "fast_match_scans_per_source_point",
                self.deterministic_config.fast_match_scans_per_source_point,
            ),
            (
                "parallel_fit_width",
                self.deterministic_config.parallel_fit_width,
            ),
            (
                "look_alike_count_scans_per_candidate",
                self.deterministic_config
                    .look_alike_count_scans_per_candidate,
            ),
            (
                "look_alike_count_scans_per_place_check",
                self.deterministic_config
                    .look_alike_count_scans_per_place_check,
            ),
            (
                "verification_scans_fixed_overhead",
                self.deterministic_config.verification_scans_fixed_overhead,
            ),
            (
                "verification_scans_per_round",
                self.deterministic_config.verification_scans_per_round,
            ),
            (
                "verification_scans_per_round_point",
                self.deterministic_config.verification_scans_per_round_point,
            ),
            (
                "pressure_scans_fixed_overhead",
                self.deterministic_config.pressure_scans_fixed_overhead,
            ),
            (
                "pressure_scans_per_keyframe",
                self.deterministic_config.pressure_scans_per_keyframe,
            ),
            (
                "pressure_scans_per_closure",
                self.deterministic_config.pressure_scans_per_closure,
            ),
            (
                "commonality_scans_fixed_overhead",
                self.deterministic_config.commonality_scans_fixed_overhead,
            ),
            (
                "commonality_scans_per_buffer_loop",
                self.deterministic_config.commonality_scans_per_buffer_loop,
            ),
            (
                "zip_scans_fixed_overhead",
                self.deterministic_config.zip_scans_fixed_overhead,
            ),
            (
                "zip_scans_per_keyframe",
                self.deterministic_config.zip_scans_per_keyframe,
            ),
            (
                "zip_scans_per_closure",
                self.deterministic_config.zip_scans_per_closure,
            ),
            (
                "solve_scans_scale",
                self.deterministic_config.solve_scans_scale,
            ),
            (
                "solve_closure_free_scans_scale",
                self.deterministic_config.solve_closure_free_scans_scale,
            ),
        ];
        for (name, count) in [
            (
                "odometry_error_estimate_trace_probes",
                self.odometry_error_estimate_trace_probes,
            ),
            ("kd_tree_leaf_points", self.kd_tree_leaf_points),
            ("fast_match_workers", self.fast_match_workers),
            ("sc_buffer_size", self.sc_buffer_size),
            ("verification_workers", self.verification_workers),
            ("verification_buffer_slots", self.verification_buffer_slots),
            (
                "solve_factorization_threads",
                self.solve_factorization_threads,
            ),
        ] {
            if count == 0 {
                return Err(format!("{name} must be >= 1"));
            }
        }
        if !(self.overshoot_warning_interval_s >= 0.0) {
            return Err("overshoot_warning_interval_s must be >= 0".into());
        }
        for (name, value) in [
            ("event_min_shift_m", self.event_min_shift_m),
            ("event_min_turn_rad", self.event_min_turn_rad),
        ] {
            if !(value >= 0.0) {
                return Err(format!("{name} must be >= 0 (got {value})"));
            }
        }
        if !(self.deterministic_config.parallel_fit_width >= 1.0) {
            return Err("parallel_fit_width must be >= 1".into());
        }
        if let Some((name, value)) = estimates.iter().find(|(_, v)| !(*v >= 0.0)) {
            return Err(format!("{name} must be >= 0 (got {value})"));
        }
        Ok(())
    }
}

impl Default for Config {
    fn default() -> Config {
        Config {
            mode: Mode::Deterministic,
            deterministic_config: DeterministicConfig::default(),
            overshoot_warning_interval_s: 10.0,
            keyframe_min_rotation_degrees: 10.0,
            keyframe_min_distance_meters: 0.5,
            closure_search_radius: 3.0,
            closure_icp_point_to_plane: true,
            closure_icp_target_resolution_m: 0.15,
            closure_icp_early_stop: true,
            drop_reseen_points: true,
            auto_aggregate_cloud_size: 2000,
            closure_target_extra_fraction: 0.3,
            closure_target_extra_keyframes: 3,
            submap_resolution: 0.1,
            closure_min_occupancy: 80,
            closure_yank_gate_width: 1.0,
            yank_slack: 1.0,
            closure_extension_skip_unreachable: true,
            closure_agreement_ruler_m: 0.15_f64.sqrt(),
            barely_fail_uncertainty_range: 0.05,
            barely_pass_uncertainty_range: 3.0,
            closure_commonality: true,
            solve_zip: true,
            decisive_pressure_rate: 1.0,
            extension_cloud_spacing: 0.25,
            solve_seed_from_accepted: true,
            solve_seed_gnc_verdicts: false,
            solve_factorization_threads: 1,
            solve_lm_relative_error_tolerance: 1e-5,
            solve_lm_max_iterations: 100,
            fast_match_workers: 2,
            sc_buffer_size: 4,
            verification_workers: 2,
            verification_buffer_slots: 2,
            solve_speed_window_poses: 500,
            closure_icp_dump_dir: String::new(),
            closure_extended_icp_max_keyframes: 16,
            closure_extended_icp_min_keyframes: 2,
            extension_round_landing_gap_cap: 5.0,
            extension_round_same_landing_score: 1.5,
            gnc_bent_state_handling: crate::solve::GncBentState::Rc4,
            closure_icp_max_iterations: 50,
            closure_gnc_inlier_probability: 0.95,
            landmark_inlier_probability: 0.9999,
            graph_change_heat_limit_m2: 100.0,
            graph_change_heat_decay_per_scan: 0.99,
            closure_uninformative_gate: true,
            robot_calibration: RobotCalibration::default(),
            odometry_error_estimate_from_lidar_range: true,
            learned_odometry_error_estimate_stiffness: 10.0,
            scan_context_num_rings: 20,
            scan_context_num_sectors: 60,
            scan_context_max_range_m: 0.0,
            scan_context_top_k: 10,
            scan_context_match_threshold: 0.4,
            scan_context_lidar_height_m: 2.0,
            scan_reach_share: 0.95,
            closure_likelihood_visibility: true,
            closure_likelihood_width_samples: 500,
            learned_odometry_error_estimate_from_closures: true,
            odometry_error_estimate_evidence_core: true,
            odometry_error_estimate_trace_probes: 32,
            pressure_check_frequency: 5,
            soft_pressure_half_log10_hazard: -0.5,
            soft_pressure_decades: 100.0,
            graph_simplify: false,
            graph_simplify_frontier_keyframes: 1000,
            graph_simplify_pass_gap_keyframes: 200,
            graph_simplify_place_radius_m: 1.0,
            graph_simplify_localized_keyframes: 50,
            graph_simplify_closures_per_pair: 1,
            graph_simplify_offset_sd_m: 0.05,
            graph_simplify_offset_sd_rad: 0.005,
            graph_simplify_chain_odometry: true,
            graph_simplify_chain_fold_max_m: 30.0,
            closure_sources: ClosureSources::ScanContext,
            closure_candidates: ClosureCandidates::Internal,
            premap_tf_mode: PremapTfMode::PremapOnly,
            premap_frame: String::new(),
            relocalization_accept_probability: 0.0,
            relocalization_separation_m: 0.0,
            landmark_closure_icp: true,
            planar_pose_graph: false,
            world_position_yaw_min_spread_over_noise: 2.0,
            kd_tree_leaf_points: 16,
            solve_log_path: String::new(),
            fit_structure_diagnostics: false,
            event_min_shift_m: 0.04,
            event_min_turn_rad: 0.004,
        }
    }
}

#[cfg(test)]
mod config_tests {
    use super::Config;

    /// The target submap's half range is 5 for the single scan and grows with the extension's source clouds.
    #[test]
    fn the_target_range_grows_with_the_extension() {
        let config = Config::default();
        assert_eq!(config.target_half_range(1), 5);
        assert_eq!(config.target_half_range(2), 6);
        assert_eq!(config.target_half_range(4), 9);
        assert_eq!(config.target_half_range(0), 5);
    }

    /// The uncertainty range must straddle the bar: barely_fail below 1, barely_pass above it.
    #[test]
    fn the_uncertainty_range_must_straddle_one() {
        assert!(Config::default().validate().is_ok());
        for (fail, pass) in [
            (1.0, 1.05),
            (1.2, 1.5),
            (0.95, 1.0),
            (0.95, 0.9),
            (f64::NAN, 1.05),
        ] {
            let config = Config {
                barely_fail_uncertainty_range: fail,
                barely_pass_uncertainty_range: pass,
                ..Config::default()
            };
            assert!(config.validate().is_err(), "{fail} {pass}");
        }
    }

    /// The learned odometry error estimate is only logged: the solve and the gates use the stated one.
    #[test]
    fn the_solve_and_gates_use_the_stated_odometry_error_estimate() {
        let config = Config {
            learned_odometry_error_estimate_from_closures: true,
            ..Config::default()
        };
        assert_eq!(
            crate::state::GscPgo::new(config).odometry_error_estimate(),
            [1.0; 4]
        );
    }
}

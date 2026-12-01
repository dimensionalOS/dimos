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

//! `Config`: every tunable of the pipeline, its defaults (module.py sends the same) and their validation; `Mode`, `ClosureSources`
//! and the deterministic-mode job estimates (`DeterministicConfig`).

/// Everything robot- and sensor-specific: what the user states about the odometry, the lidar range tables the odometry
/// error estimate can follow instead, and how far to distrust an ICP fit's covariance (`IcpDistrust`). The rest of `Config` is the method.
#[derive(Debug, Clone, Default)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(default, deny_unknown_fields)
)]
pub struct RobotCalibration {
    pub odometry_error_estimate: OdometryErrorEstimateTable,
    pub lidar_range: crate::odometry_error_estimate::lidar_range::LidarRangeConfig,
    pub icp_distrust: IcpDistrust,
}

/// The stated odometry error estimate: drift random walk per source (xy, z, yaw, tilt), sd per sqrt m travelled and per
/// sqrt rad turned; defaults fit Mid-360 FAST-LIO. Rule: calibrated data, fit to GT on a different recording than the ones
/// it is tested on (see `lidar_range`).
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

/// How much larger a closure's real error variance is than its ICP fit's covariance claims, per block: the rotation
/// block's variance x `rotation`, the translation block's x `translation` (S C S, `connection_fit::calibrated`); the
/// starting value, refined live. Starting value's rule: fit offline on every recording's committed closures
/// (benchmark/fit_closure_variance.py): for each pair overlapping in both ends, closure j's residual predicted from closure i through the odometry, d; each
/// block's k is where the median over pairs of d_b^T (k (1 - rho)(F_i + F_j)_b + O_b)^-1 d_b equals chi-square(3)'s
/// median (F: fit covariances, O: the odometry between their ends, rho: `shared_scans`). It reads every committed
/// closure before any GNC verdict and no solve residual, so GNC's cutoff does not truncate it; the median holds with up
/// to half the pairs from wrong places. Pooled over the 2026-11-30 battery's 17 recordings (2807 pairs): rotation 21.4
/// (leave-one-recording-out 17.8-25.0), translation 0.714 (0.68-0.78).
#[derive(Debug, Clone)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(default, deny_unknown_fields)
)]
pub struct IcpDistrust {
    pub rotation: f64,
    pub translation: f64,
}

impl Default for IcpDistrust {
    fn default() -> IcpDistrust {
        IcpDistrust { rotation: 21.4, translation: 0.714 }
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
    /// No place recognition: the external inputs (landmark sightings, world positions) close loops; a landmark seen again on a
    /// later visit seeds an ICP closure between the two sighting keyframes (`landmark_closure_icp`) so the clouds line up.
    InputsOnly,
}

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
    /// This machine's worker pool width (threads), a property of the machine the estimates describe, so holds depend on
    /// the config only, not on where it runs. A fit job's parallel look-alike fits are charged on its share of it
    /// (`Config::fit_job_width`: the pool over the fit jobs that run at once). 1 = charged one after another.
    pub parallel_fit_width: f64,
    /// The fast match's look-alike count (`LookAlikes::count_past`), charged once it is known: per scan-context candidate
    /// scored and per same-place check against a place already counted (its work grows with the places found).
    pub look_alike_count_scans_per_candidate: f64,
    pub look_alike_count_scans_per_place_check: f64,
    /// Verification (extension): fixed at start, and per round plus per point of that round's source cloud and target.
    pub verification_scans_fixed_overhead: f64,
    pub verification_scans_per_round: f64,
    pub verification_scans_per_round_point: f64,
    /// Solve: scale * keyframes^keyframe_power * (1 + closures)^closure_power * (1 + rejected by newest adopted solve)^rejected_power
    /// * (1 + the newest adopted solve's GNC rounds) (one Levenberg-Marquardt solve per round; `solve_estimate_scans`).
    pub solve_scans_scale: f64,
    pub solve_keyframe_power: f64,
    pub solve_closure_power: f64,
    pub solve_rejected_power: f64,
    /// A solve with no closures (only landmark sightings or world positions): closure_free_scale * keyframes^closure_free_power.
    pub solve_closure_free_scans_scale: f64,
    pub solve_closure_free_keyframe_power: f64,
    /// The merge (`schedule::adoption`): preparing the adoption's new graph version, per keyframe.
    pub merge_scans_per_keyframe: f64,
    /// The loop-overlap pressure: fixed, per keyframe and per committed closure.
    pub pressure_scans_fixed_overhead: f64,
    pub pressure_scans_per_keyframe: f64,
    pub pressure_scans_per_closure: f64,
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
            // the battery's Mac solve-cost fit at zero closures (17 maps: 3.585e-5 n^1.651 scans), times the margin the
            // closure model above keeps over those measured solves (its 1st percentile, 18.4x); the closure model, fit where
            // every solve has closures, overstates a closure-free one (huge_fastlio tags-only: 105 s modeled, 1.4 s on the Mac)
            solve_closure_free_scans_scale: 6.606e-4,
            solve_closure_free_keyframe_power: 1.651,
            merge_scans_per_keyframe: 3.0032671115943386e-07,
            pressure_scans_fixed_overhead: 0.0007777038336858567,
            pressure_scans_per_keyframe: 8.708997476399469e-06,
            pressure_scans_per_closure: 1.2578234731596874e-05,
        }
    }
}

impl Config {
    /// The threads one fit job's parallel fits get: the machine's worker pool (`DeterministicConfig::parallel_fit_width`)
    /// shared evenly by the fit jobs that can run at once (`fast_match_workers` + `verification_workers`), at least one.
    pub fn fit_job_width(&self) -> f64 {
        let jobs = (self.fast_match_workers + self.verification_workers).max(1) as f64;
        (self.deterministic_config.parallel_fit_width / jobs).max(1.0)
    }
    /// (rotation, translation) variance components on a fit's covariance (`connection_fit::calibrated`).
    pub fn closure_fit_components(&self) -> [f64; 2] {
        let k = &self.robot_calibration.icp_distrust;
        [k.rotation, k.translation]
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
    /// A scan becomes a keyframe once the body turned more than this (degrees) or moved more than
    /// `keyframe_min_distance_meters` since the last keyframe. Rule: the motion after which a scan sees enough new
    /// structure to be its own place in the graph (a small fraction of the scan reach);
    /// smaller = more keyframes, a bigger graph and more closure searches.
    pub keyframe_min_rotation_degrees: f64,
    pub keyframe_min_distance_meters: f64,
    /// How far apart (m) two keyframes may be and still be one place: the position-only candidate search, the floor of
    /// the same-place test and the loop-overlap pressure, and how far an extension cloud may land from the single fit.
    /// Rule: the offset between two visits' paths at which their scans still share most of their structure (under the
    /// scan reach; a corridor's width indoors).
    pub closure_search_radius: f64,
    /// A closure's noise also counts where its fit would land from other starts (Brossard, Bonnabel & Barrau, RA-L 2020,
    /// "A New Approach to 3D ICP Covariance Estimation"): the fit reruns from unscented sigma points of the start's
    /// uncertainty (position uniform within `closure_search_radius`, yaw within one scan-context sector) and the spread of
    /// where it lands adds to the fit's own covariance (false = the fit's covariance alone).
    pub closure_noise_init_spread: bool,
    /// Point-to-plane closure ICP (false = point-to-point).
    pub closure_icp_point_to_plane: bool,
    /// Single-scan ICP aligns against the target voxelized at this (m; fitness/overlap still use the full target); 0 =
    /// the full target. A compute budget. Rule: the coarsest target grid whose quantization floor (this / √12 per axis,
    /// with submap_resolution's added in quadrature) stays below the accuracy you need from a closure; coarser = faster
    /// ICP, a wider closure covariance and a wider inlier gate (`ClosureSearch::inlier_squared_distance`). 0.15 m gives a
    /// 5.2 cm floor sd with the 0.1 m submap grid.
    pub closure_icp_target_resolution_m: f64,
    /// Single-scan ICP stops early (an ICP reject) once its overlapping points' mean squared distance can no longer get
    /// under the fitness gate (`connection_fit::FitnessGate`).
    pub closure_icp_early_stop: bool,
    /// Drop points a scan re-sends from the previous scan (e.g. the Go2 L1 republishing) from every keyframe cloud: a
    /// point within both copies' f32 rounding of a previous point in the odometry frame (`keyframes::reseen`).
    pub drop_reseen_points: bool,
    /// Min points (voxelized at submap_resolution) a keyframe cloud gathers before a due keyframe is made; 0 = the keyframe's own scan.
    /// Rule: enough points for a single-scan fit to pin all six degrees of freedom and for scan context to fill its
    /// rings; a sparse lidar (Go2 L1) gathers several scans to reach it, a dense one (Mid-360) one.
    pub auto_aggregate_cloud_size: usize,
    /// Target submap half range = ceil(clouds x (1 + extra_fraction)) + extra_keyframes (`Config::target_half_range`).
    pub closure_target_extra_fraction: f64,
    pub closure_target_extra_keyframes: usize,
    pub submap_resolution: f64,
    /// Structure-spread gate: minimum occupied Scan-Context cells. 0 disables. Rule: the fewest cells (of rings x
    /// sectors) a scan must fill to be told apart from other places; open ground or a scan of one wall fills few.
    pub closure_min_occupancy: i32,
    /// k (> 0) in the yank gate's required confidence 1 - exp(-yank_stdevs^2 / 2k^2): the yank is measured in k
    /// predicted standard deviations. Rule: 1 when the graph's and the closure's covariances are as stated; k > 1 widens
    /// both by k for covariances believed too small.
    pub closure_yank_gate_width: f64,
    /// The yank gate weighs a closure's jump against the odometry chain's uncertainty alone, not the solved graph's: the
    /// solved graph already trusts closures that no later closure has confirmed, so a first wrong one would veto the
    /// right ones after it (false = the solved graph's).
    pub closure_yank_gate_odometry_only: bool,
    /// Higher means more loops get past the yank gate: how many times the stated odometry error estimate the true drift
    /// may be, for the gate only (`yank_gate::yank_evidence`, the yank priced under a drift scale log-uniform in [1, this]);
    /// 1 = trust it, a yank costs z²/2. Rule: 1; a too-small odometry error estimate is fixed in robot_calibration.
    pub yank_slack: f64,
    /// Skip extending a candidate whose bar a full stack could not reach at its single scan's evidence per keyframe.
    pub closure_extension_skip_unreachable: bool,
    /// How far apart (m) two fits of one place may land and still agree: sqrt(0.15), 0.0.6's ICP pairing distance (the
    /// original PGO's 0.15 m² fitness threshold as a distance).
    pub closure_agreement_ruler_m: f64,
    /// Uncertainty range as evidence/bar ratios: >= pass (> 1) accepts, <= fail (< 1) rejects, between extends (`UncertaintyRange`).
    /// Rules: barely_pass = how many times its bar a single scan's evidence must be to be accepted without extending
    /// (the margin for a single fit's evidence being overstated); barely_fail = the fraction of its bar under which a
    /// single scan is not worth extending. Both ends close to 1 over the extension's rounds.
    pub barely_fail_uncertainty_range: f64,
    pub barely_pass_uncertainty_range: f64,
    /// How much the pressure keeps the uncertainty range wide: its narrowing is stretched by 1 / (1 - pressure)^this.
    /// Rule: 1 stretches it by 1 / (1 - pressure), the odds-like factor by which an unclosed loop being near makes a
    /// wrong verdict costlier; 0 = pressure does not matter.
    pub decisive_pressure_rate: f64,
    /// Odometry distance between an extension's source clouds, as a fraction of the mean scan reach. Rule: consecutive
    /// clouds should share most of their view (1 - this of it), so their fits can agree, while each adds new structure.
    pub extension_cloud_spacing: f64,
    /// Seed a solve from the accepted graph when it already fits every closure GNC would weigh; otherwise from the odometry.
    pub solve_seed_from_accepted: bool,
    /// GNC starts from the newest adopted solve's verdicts (rejected closures start out).
    pub solve_seed_gnc_verdicts: bool,
    /// Threads each of the solve's sparse factorizations may use (1 = sequential). Rule: the fewest that is not slower;
    /// faer's parallel factorization on the shared pool took a huge_l1 solve from 11.5 s to 69 s (same graph) and gained
    /// nothing on huge_fastlio's largest.
    pub solve_factorization_threads: usize,
    /// Levenberg-Marquardt stops once a taken step lowers the cost by no more than this x (cost + 1) (and a Huber
    /// reweighting round likewise): the relative drop where the cost is large, the absolute drop where it is under one,
    /// as GTSAM's LM defaults (relativeErrorTol and absoluteErrorTol both 1e-5). 1e-5 is what 0.0.6 used at every LM
    /// call; a stop at f64's resolution instead ran up to 1,339 iterations per call on huge_l1 (a 262 s solve).
    pub solve_lm_relative_error_tolerance: f64,
    /// Levenberg-Marquardt's iteration limit per call (a GNC round, the polish, the evidence solve); reaching it reports
    /// not converged. 100 is what 0.0.6 used (a GTSAM-style maxIterations). On huge_l1 a few calls per solve otherwise
    /// ran thousands of iterations (its solves 2.9 s at most with the limit, 197 s without; small maps never reach it).
    pub solve_lm_max_iterations: usize,
    /// Search pipeline (`schedule::closure_search`): candidate buffer -> fast-match workers; uncertain matches -> verification buffer -> workers.
    /// Rules: workers = the threads the machine can give closure search beside the scan thread and the solve; a buffer
    /// holds about the candidates that arrive while its workers are busy (past it the worst is dropped).
    pub fast_match_workers: usize,
    pub sc_buffer_size: usize,
    pub verification_workers: usize,
    pub verification_buffer_slots: usize,
    /// Recent speed (`recent_speed`, diagnostics only) is the median over the newest this many steps between distinct
    /// odometry poses. Rule: the poses of the last few seconds of motion.
    pub solve_speed_window_poses: usize,
    /// When set, each candidate ICP writes `<dir>/<source>_<target>.icp` (clouds as ICP got them, then its result; see `dump_icp`).
    pub closure_icp_dump_dir: String,
    /// Extension: an uncertain candidate fits up to this many source clouds (the single scan's and one more per round,
    /// each seeded by the single fit); 0 = off. Rule: the most rounds a verification may cost (each is one ICP on a
    /// growing target); a candidate that could not reach its bar at this many clouds is decided at once.
    pub closure_extended_icp_max_keyframes: usize,
    /// How the solve undoes the bend GNC's looser rounds put in before it rejected the closures behind it ("rc4": rounds
    /// warm-start, the final solve also runs from the start and the lower cost wins; "gtsam": every round from the start).
    pub gnc_bent_state_handling: crate::solve::GncBentState,
    /// Closure ICP iteration cap (single fit and each extension round; the single fit's pairing distance is derived,
    /// `ClosureSearch::seed_correspondence_distance`). Rule: a compute budget, the most nearest-neighbour passes one fit
    /// may cost (the deterministic job estimates cover it); see `connection_fit::icp_with_early_stop` for a fit still
    /// moving at the cap.
    pub closure_icp_max_iterations: u64,
    /// The chance, in (0, 1), that GNC keeps a closure whose error is as its fit's covariance states: 1 minus it is the
    /// share of such closures you accept losing for a tighter cutoff on the rest (chi-square on the closure's dof; it
    /// also sets the polish's Huber threshold, PCM's and the same-place test's cutoffs). 0.95 is 0.0.6's; GTSAM's default
    /// is 0.99.
    pub closure_gnc_inlier_probability: f64,
    /// GNC with the Geman-McClure loss (Yang et al. 2020; GTSAM's GncLossType::GM) instead of truncated least squares: a
    /// closure past the cutoff keeps a weight that falls with its residual instead of being dropped (false = TLS).
    pub closure_gnc_geman_mcclure: bool,
    /// The solve weighs closures at their fits' covariances with the rotation and translation blocks each times what the
    /// committed closures' pass-mates measure that component to miss (`solve::loop_error`, variance component estimation;
    /// >= 1), every solve (false = the fits' covariances).
    pub closure_noise_from_pass_mates: bool,
    /// False: no closure is rejected as uninformative (graph surer of its two ends than ICP).
    pub closure_uninformative_gate: bool,
    /// Everything robot- and sensor-specific (`RobotCalibration`).
    pub robot_calibration: RobotCalibration,
    /// Odometry error estimate follows the lidar range (`robot_calibration.lidar_range`), replacing
    /// `robot_calibration.odometry_error_estimate` on each update.
    pub odometry_error_estimate_from_lidar_range: bool,
    /// Learner plasticity: how many closed loops' evidence the stated estimate counts as (0 = closures alone, infinite = never learn).
    /// Prior sd of the ln estimate = sqrt(2 / this), the standard error of a variance from that many checks.
    pub learned_odometry_error_estimate_stiffness: f64,
    /// Scan context (Kim & Kim 2018) grid: rings x sectors of a polar max-height image out to the max range (0 = the
    /// first keyframe's `scan_reach_share` range). Rules: a sector (360° / sectors) is the yaw error the single-scan
    /// fit may be seeded with (it must converge from it); a ring (range / rings) is the radial offset between two
    /// visits that still keeps their structure in the same ring. 20 x 60 is Kim & Kim's.
    pub scan_context_num_rings: i32,
    pub scan_context_num_sectors: i32,
    pub scan_context_max_range_m: f64,
    /// Ring-key neighbours scored on the full descriptor per keyframe. Rule: the compute per keyframe (it is linear in
    /// this) against how far down the ring-key order a true match may rank.
    pub scan_context_top_k: i32,
    /// Cosine distance (0..2) under which two descriptors count as a match. Rule: loose enough to propose every true
    /// revisit; the fit, the yank gate and the look-alike count reject the false ones. 0.4 is Kim & Kim's.
    pub scan_context_match_threshold: f64,
    /// Added to body-frame z so the ground's cells are positive. Rule: at least the sensor's height above the lowest
    /// structure it sees (0 marks an empty cell).
    pub scan_context_lidar_height_m: f64,
    /// A scan's reach (loop-overlap sensor range, extension spacing and lever, auto scan-context range) is the planar
    /// range within which this share of its points lie. Rule: all but the stray far returns (glass, rain, sky).
    pub scan_reach_share: f64,
    /// Score only source points a target scan could see (`connection_fit::likelihood_ratio`).
    pub closure_likelihood_visibility: bool,
    /// The likelihood's width (the clouds' median thickness and spacing) is measured on about this many points per cloud
    /// (> 0). Rule: a sample median's standard error is about 1.25 / sqrt(this) of the spread over points (~6% at 500);
    /// the compute is linear in it.
    pub closure_likelihood_width_samples: usize,
    /// Estimate the odometry noise variances from kept closures (`learned_odometry_error_estimate`); logged only, nothing uses them.
    pub learned_odometry_error_estimate_from_closures: bool,
    /// Noise learner reads only kept closures that agree pairwise around raw-odometry cycles (the PCM core).
    pub odometry_error_estimate_evidence_core: bool,
    /// Recompute the loop-overlap pressure (`loop_overlap`) on every this-many-th scan, reusing it in between; 0 = never.
    /// A check requests a job only if the graph changed since the last one. Rule: how many scans a pressure may lag
    /// a graph change by, besides its job's own estimate (about the scans between keyframes).
    pub pressure_check_frequency: usize,
    /// `soft_pressure` (display only): 50% where log10 of the loop hazard is this, 0% this many decades below (log-compressed).
    /// Rule: what a viewer should see as "half" and "none"; nothing decides on it.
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
    /// How far a removed keyframe's frozen offset from its node may be off (m, rad, one sd): an edge reaching a node through
    /// one carries this much more variance per such end, so the adopted graph it was read from is not taken as exact.
    pub graph_simplify_offset_sd_m: f64,
    pub graph_simplify_offset_sd_rad: f64,
    /// Odometry folds between consecutive kept keyframes (true), or follows the nodes removed keyframes ride (false).
    pub graph_simplify_chain_odometry: bool,
    /// ...folding at most this many metres between kept keyframes; past it the walk rides the current place's node.
    pub graph_simplify_chain_fold_max_m: f64,
    /// `scan_context` (default): scan-context proposals; `inputs_only`: none, only landmark sightings and world positions (`ClosureSources`).
    pub closure_sources: ClosureSources,
    /// With `inputs_only`: a landmark re-seen on a later visit proposes an ICP closure between its two sighting keyframes.
    pub landmark_closure_icp: bool,
    /// 2D: odometry is taken as x, y, yaw (z, roll, pitch dropped, the cloud levelled), closures, sightings and world positions
    /// are measured in that level frame, and the solve holds every keyframe's z, roll and pitch at 0 (no z or tilt drift).
    pub planar_pose_graph: bool,
    /// A solve with landmark sightings starts from one with the odometry's xy variances times this (<= 1 = off): a long
    /// loop's re-sighting is otherwise out of reach of a solve from the drifted odometry, and GNC drops it as an outlier.
    pub landmark_warm_start_xy_variance_scale: f64,
    /// ...then a solve per stage, each from the last with that scale divided by this, down to the stated variances.
    pub landmark_warm_start_xy_variance_ladder: f64,
    /// A loop_closure_event goes out only once some keyframe moved past this (m) or `event_min_turn_rad` since consumers
    /// last heard it; smaller moves add up until one does. Default 4 cm, the ray tracer's reform `min_shift_m`.
    pub event_min_shift_m: f64,
    pub event_min_turn_rad: f64,
}

impl Config {
    /// The closure target submap's half range with `clouds` source clouds in the extension (1: the single scan).
    pub fn target_half_range(&self, clouds: usize) -> usize {
        (clouds.max(1) as f64 * (1.0 + self.closure_target_extra_fraction.max(0.0))).ceil() as usize
            + self.closure_target_extra_keyframes
    }
    /// An error naming the first setting out of its allowed range, if any.
    // the negated comparisons reject NaN too
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    pub fn validate(&self) -> Result<(), String> {
        if self.odometry_error_estimate_from_lidar_range {
            self.robot_calibration.lidar_range.validate()?;
        }
        if !(self.closure_yank_gate_width > 0.0) {
            return Err(format!("closure_yank_gate_width must be > 0 (got {})", self.closure_yank_gate_width));
        }
        if self.closure_likelihood_width_samples == 0 {
            return Err("closure_likelihood_width_samples must be > 0".to_string());
        }
        if !(self.scan_reach_share > 0.0 && self.scan_reach_share <= 1.0) {
            return Err(format!("scan_reach_share must be in (0, 1] (got {})", self.scan_reach_share));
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
            ("fast_match_scans_fixed_overhead", self.deterministic_config.fast_match_scans_fixed_overhead),
            ("fast_match_scans_per_keyframe", self.deterministic_config.fast_match_scans_per_keyframe),
            ("fast_match_scans_per_point", self.deterministic_config.fast_match_scans_per_point),
            ("fast_match_scans_per_source_point", self.deterministic_config.fast_match_scans_per_source_point),
            ("parallel_fit_width", self.deterministic_config.parallel_fit_width),
            ("look_alike_count_scans_per_candidate", self.deterministic_config.look_alike_count_scans_per_candidate),
            ("look_alike_count_scans_per_place_check", self.deterministic_config.look_alike_count_scans_per_place_check),
            ("verification_scans_fixed_overhead", self.deterministic_config.verification_scans_fixed_overhead),
            ("verification_scans_per_round", self.deterministic_config.verification_scans_per_round),
            ("verification_scans_per_round_point", self.deterministic_config.verification_scans_per_round_point),
            ("pressure_scans_fixed_overhead", self.deterministic_config.pressure_scans_fixed_overhead),
            ("pressure_scans_per_keyframe", self.deterministic_config.pressure_scans_per_keyframe),
            ("pressure_scans_per_closure", self.deterministic_config.pressure_scans_per_closure),
            ("solve_scans_scale", self.deterministic_config.solve_scans_scale),
            ("solve_closure_free_scans_scale", self.deterministic_config.solve_closure_free_scans_scale),
        ];
        for (name, count) in [
            ("fast_match_workers", self.fast_match_workers),
            ("sc_buffer_size", self.sc_buffer_size),
            ("verification_workers", self.verification_workers),
            ("verification_buffer_slots", self.verification_buffer_slots),
            ("solve_factorization_threads", self.solve_factorization_threads),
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
            closure_noise_init_spread: false,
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
            closure_yank_gate_odometry_only: false,
            yank_slack: 1.0,
            closure_extension_skip_unreachable: true,
            closure_agreement_ruler_m: 0.15_f64.sqrt(),
            barely_fail_uncertainty_range: 0.05,
            barely_pass_uncertainty_range: 3.0,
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
            gnc_bent_state_handling: crate::solve::GncBentState::Rc4,
            closure_icp_max_iterations: 50,
            closure_gnc_inlier_probability: 0.95,
            closure_gnc_geman_mcclure: false,
            closure_noise_from_pass_mates: false,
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
            landmark_closure_icp: true,
            planar_pose_graph: false,
            landmark_warm_start_xy_variance_scale: 1000.0,
            landmark_warm_start_xy_variance_ladder: 10.0,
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
        let config = Config { learned_odometry_error_estimate_from_closures: true, ..Config::default() };
        assert_eq!(crate::state::GscPgo::new(config).odometry_error_estimate(), [1.0; 4]);
    }
}

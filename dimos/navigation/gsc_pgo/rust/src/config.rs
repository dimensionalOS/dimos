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
    /// Fast match (search up to the extension): fixed, per keyframe (scan-context lookup; none for a retry), per point, per source point.
    pub fast_match_scans_fixed_overhead: f64,
    pub fast_match_scans_per_keyframe: f64,
    pub fast_match_scans_per_point: f64,
    pub fast_match_scans_per_source_point: f64,
    /// Verification (extension): fixed at start, and per round plus per point of that round's source cloud and target.
    pub verification_scans_fixed_overhead: f64,
    pub verification_scans_per_round: f64,
    pub verification_scans_per_round_point: f64,
    /// Solve: scale * keyframes^keyframe_power * (1 + closures)^closure_power * (1 + rejected by newest adopted solve)^rejected_power.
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
    /// A source point within this distance (m) of its nearest target point overlaps it: the refinement's pairing gate,
    /// the fitness's inliers, the patch a surface normal and a point's thickness are fit over. Rule: the largest gap
    /// between the same surface seen on two visits after a correct fit (both clouds' grids, the lidar's noise, the
    /// submap's own odometry distortion); larger lets a wrong fit's points count as overlapping. 0.387 m (sqrt 0.15 m²,
    /// the old squared cutoff) is 0.0.6's, not derived.
    pub closure_icp_inlier_distance_m: f64,
    /// A closure whose fitness (inlier mean squared distance / overlap) exceeds this squared (m) is rejected. Rule: the
    /// inlier distance (the default): a fully overlapping fit never fails it (every inlier is within it), and a fit
    /// fails as its overlap falls under its inliers' mean square / this²; smaller also rejects close but loose fits.
    pub closure_icp_max_fitness_m: f64,
    /// Point-to-plane closure ICP (false = point-to-point).
    pub closure_icp_point_to_plane: bool,
    /// Single-scan ICP aligns against the target voxelized at this (m; fitness/overlap still use the full target); 0 =
    /// the full target. Rule: the coarsest grid that still keeps the structure the fit aligns on (well under the inlier
    /// distance); coarser is faster and raises the closure covariance's grid floor ((this² + submap_resolution²) / 12).
    pub closure_icp_target_resolution_m: f64,
    /// Single-scan ICP stops early (an ICP reject) once its fitness can no longer pass `closure_icp_max_fitness_m`².
    pub closure_icp_early_stop: bool,
    /// Drop points a scan re-sends from the previous scan (e.g. the Go2 L1 republishing) from every keyframe cloud.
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
    /// Observability gate (Zhang 2016 / X-ICP degeneracy factor): the share of a scan's surface-normal scatter along its
    /// least-constrained direction (0 = a plane or corridor a fit can slide along, 1/3 = every direction equally) under
    /// which it is not fit. 0 disables. Rule: the least share of the scan's surfaces that must face its weakest direction
    /// for a single fit to pin it; the fit's covariance already widens along weak directions, so this only spares the
    /// fit's compute. 0.05 is 0.0.6's, not derived.
    pub closure_min_degeneracy: f64,
    /// k (> 0) in the yank gate's required confidence 1 - exp(-yank_stdevs^2 / 2k^2): the yank is measured in k
    /// predicted standard deviations. Rule: 1 when the graph's and the closure's covariances are as stated; k > 1 widens
    /// both by k for covariances believed too small.
    pub closure_yank_gate_width: f64,
    /// How many times the stated odometry error estimate the true drift may be (`yank_gate::yank_evidence`); 1 = trust it.
    /// The yank is priced under a drift scale log-uniform in [1, this]. Rule: the ratio of the worst odometry failure
    /// still to be closed (a slip, a long featureless stretch) to the calibrated estimate; past it a yank costs z²/2 at
    /// that scale. 100 is 0.0.6's (not measured).
    pub closure_yank_drift_range: f64,
    /// Skip extending a candidate whose bar a full stack could not reach at its single scan's evidence per keyframe.
    pub closure_extension_skip_unreachable: bool,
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
    /// Yank gate scores an extension by median cloud ratio x exp(s (1 - d^2)) per step (d: how far consecutive fits place
    /// the source apart, in inlier distances; a cloud that did not fit has d = inf, factor 0); 0 = median only.
    /// Rule: s is the evidence (nats) a step's disagreement costs per unit of d² past one inlier distance (agreement
    /// within it earns up to s).
    pub compounding_agreement_sensitivity: f64,
    /// Seed a solve from the accepted graph when it already fits every closure GNC would weigh; otherwise from the odometry.
    pub solve_seed_from_accepted: bool,
    /// GNC starts from the newest adopted solve's verdicts (rejected closures start out).
    pub solve_seed_gnc_verdicts: bool,
    /// Threads each of the solve's sparse factorizations may use (1 = sequential). Rule: the fewest that is not slower;
    /// faer's parallel factorization on the shared pool took a huge_l1 solve from 11.5 s to 69 s (same graph) and gained
    /// nothing on huge_fastlio's largest.
    pub solve_factorization_threads: usize,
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
    /// GNC's μ grows by this factor per round (> 1): the band of residuals it has not decided yet,
    /// (μ/(μ+1), (μ+1)/μ)·c̄², narrows by about this factor a round once μ > 1, and each round re-solves, so nearer 1
    /// tracks the continuation more closely (no closure decided before the solve has moved it) at more rounds; 1.4 is
    /// Yang et al. 2020's (Remark 5), set by experiment.
    pub closure_gnc_mu_growth: f64,
    /// False: no closure is rejected as uninformative (graph surer of its two ends than ICP).
    pub closure_uninformative_gate: bool,
    /// Odometry drift random walk per source (xy, z, yaw, tilt): sd per sqrt m travelled and per sqrt rad turned; defaults fit Mid-360 FAST-LIO.
    /// Rule: calibrated data, fit to GT on a different recording than the ones it is tested on (see `lidar_range`).
    pub odometry_error_estimate_xy_per_sqrt_m: f64,
    pub odometry_error_estimate_xy_per_sqrt_rad: f64,
    pub odometry_error_estimate_z_per_sqrt_m: f64,
    pub odometry_error_estimate_z_per_sqrt_rad: f64,
    pub odometry_error_estimate_yaw_per_sqrt_m: f64,
    pub odometry_error_estimate_yaw_per_sqrt_rad: f64,
    pub odometry_error_estimate_tilt_per_sqrt_m: f64,
    pub odometry_error_estimate_tilt_per_sqrt_rad: f64,
    /// Odometry error estimate follows the lidar range (`lidar_range`), replacing `odometry_error_estimate_*` on each update.
    pub odometry_error_estimate_from_lidar_range: bool,
    pub lidar_range: crate::odometry_error_estimate::lidar_range::LidarRangeConfig,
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
    /// On rejection, try the keyframe's next scan-context match, up to 1 + floor(sqrt(min(ceil(1 / (1 - pressure)), top_k - 1))) tries.
    pub closure_alternative_places: bool,
    /// Alternative places are tried only at or above this pressure. Rule: the chance of an unclosed loop being near at
    /// which a rejected match's runners-up are worth their fast matches.
    pub closure_alternative_places_min_pressure: f64,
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
            self.lidar_range.validate()?;
        }
        if !(self.closure_gnc_mu_growth > 1.0) {
            return Err(format!("closure_gnc_mu_growth must be > 1 (got {})", self.closure_gnc_mu_growth));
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
        if let Some((name, value)) = estimates.iter().find(|(_, v)| !(*v >= 0.0)) {
            return Err(format!("{name} must be >= 0 (got {value})"));
        }
        Ok(())
    }
    /// `closure_icp_inlier_distance_m` squared, the form ICP compares against.
    pub fn closure_inlier_squared_distance(&self) -> f64 {
        self.closure_icp_inlier_distance_m.powi(2)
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
            closure_icp_inlier_distance_m: 0.3872983346207417,
            closure_icp_max_fitness_m: 0.3872983346207417,
            closure_icp_point_to_plane: true,
            closure_icp_target_resolution_m: 0.15,
            closure_icp_early_stop: true,
            drop_reseen_points: true,
            auto_aggregate_cloud_size: 2000,
            closure_target_extra_fraction: 0.3,
            closure_target_extra_keyframes: 3,
            submap_resolution: 0.1,
            closure_min_occupancy: 80,
            closure_min_degeneracy: 0.05,
            closure_yank_gate_width: 1.0,
            closure_yank_drift_range: 100.0,
            closure_extension_skip_unreachable: true,
            barely_fail_uncertainty_range: 0.05,
            barely_pass_uncertainty_range: 3.0,
            decisive_pressure_rate: 1.0,
            extension_cloud_spacing: 0.25,
            compounding_agreement_sensitivity: 1.5,
            solve_seed_from_accepted: true,
            solve_seed_gnc_verdicts: false,
            solve_factorization_threads: 1,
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
            closure_gnc_mu_growth: 1.4,
            closure_uninformative_gate: true,
            odometry_error_estimate_xy_per_sqrt_m: 3.91e-4,
            odometry_error_estimate_xy_per_sqrt_rad: 6.35e-3,
            odometry_error_estimate_z_per_sqrt_m: 6.42e-4,
            odometry_error_estimate_z_per_sqrt_rad: 3.86e-3,
            odometry_error_estimate_yaw_per_sqrt_m: 1e-6,
            odometry_error_estimate_yaw_per_sqrt_rad: 8.66e-3,
            odometry_error_estimate_tilt_per_sqrt_m: 6.91e-4,
            odometry_error_estimate_tilt_per_sqrt_rad: 3.3e-3,
            odometry_error_estimate_from_lidar_range: true,
            lidar_range: crate::odometry_error_estimate::lidar_range::LidarRangeConfig::default(),
            learned_odometry_error_estimate_stiffness: 10.0,
            scan_context_num_rings: 20,
            scan_context_num_sectors: 60,
            scan_context_max_range_m: 0.0,
            scan_context_top_k: 10,
            scan_context_match_threshold: 0.4,
            scan_context_lidar_height_m: 2.0,
            scan_reach_share: 0.95,
            closure_alternative_places: true,
            closure_alternative_places_min_pressure: 0.8,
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

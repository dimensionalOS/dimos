# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Lidar loop closure (Rust): closure candidates from a place-recognition module (scan_context), gated ICP, and a background GNC pose graph solve.

Takes only lidar scans and tf: each scan is posed by odom_frame -> body_frame and its points put in body_frame, both from
tf at the scan's stamp, so a scan may be in any frame (sensor, body, or a fixed one like world).
"""

from __future__ import annotations

import math
from typing import Any

from pydantic import Field, model_validator

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import IO, In, Out
from dimos.msgs.gsc_msgs.ClosureCandidate import ClosureCandidate
from dimos.msgs.gsc_msgs.ClosureEdgeArray import ClosureEdgeArray
from dimos.msgs.gsc_msgs.KeyframeArray import KeyframeArray
from dimos.msgs.gsc_msgs.LocationConstraint import LocationConstraint
from dimos.msgs.gsc_msgs.LoopClosureEvent import LoopClosureEvent
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.nav_msgs.Path import Path
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.visualization_msgs.InteractiveMarkerUpdate import InteractiveMarkerUpdate
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


# Mid-360 + FAST-LIO/Point-LIO odometry error estimate fitted to ground truth; default for fields robot_calibration omits
MID360_ODOMETRY_ERROR_ESTIMATE = {
    "xy_per_sqrt_m": 3.91e-4,
    "xy_per_sqrt_rad": 6.35e-3,
    "z_per_sqrt_m": 6.42e-4,
    "z_per_sqrt_rad": 3.86e-3,
    "yaw_per_sqrt_m": 1e-6,
    "yaw_per_sqrt_rad": 8.66e-3,
    "tilt_per_sqrt_m": 6.91e-4,
    "tilt_per_sqrt_rad": 3.3e-3,
}


class PGOConfig(NativeModuleConfig):
    # "deterministic": jobs held to deterministic_config estimates (same graph on any machine); "fast": land on finish
    mode: str = "deterministic"
    # overshoot warnings are logged at most once per this many seconds of data
    overshoot_warning_interval_s: float = 10.0
    # per-job cost estimates in scans (a job holds ceil(estimate) scans, at least one; *_power are unitless exponents)
    deterministic_config: dict[str, float] = Field(
        default_factory=lambda: {
            "fast_match_scans_fixed_overhead": 1.3885433563125162,
            "fast_match_scans_per_point": 7.970467536600849e-05,
            "fast_match_scans_per_source_point": 0.00019838511484150277,
            "parallel_fit_width": 1.0,
            "look_alike_count_scans_per_place_check": 0.0,
            "verification_scans_fixed_overhead": 5.036066465159226,
            "verification_scans_per_round": 0.7489339387672495,
            "verification_scans_per_round_point": 6.563647896724165e-05,
            "solve_scans_scale": 9.097483642429608e-05,
            "solve_keyframe_power": 2.017,
            "solve_closure_power": -0.215,
            "solve_rejected_power": 0.558,
            "solve_rounds_power": 1.0,
            "solve_closure_free_scans_scale": 6.606e-4,
            "solve_closure_free_keyframe_power": 1.651,
            "merge_scans_per_keyframe": 3.0032671115943386e-07,
            "pressure_scans_fixed_overhead": 0.0007777038336858567,
            "pressure_scans_per_keyframe": 8.708997476399469e-06,
            "pressure_scans_per_closure": 1.2578234731596874e-05,
        }
    )
    source_dir: str | None = "packages/dimos-navigation/crates/dimos-gsc-pgo"
    executable: str = "result/bin/gsc-pgo"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-gsc-pgo"
    stdin_config: bool = True

    # tf poses body_frame in odom_frame; the map_frame -> odom_frame correction goes back on tf
    map_frame: str = "map"
    odom_frame: str = "odom"
    body_frame: str = "base_link"

    # Prior map to relocalize on: a Map Editor premap .db or .mcap ("" = none) and its map name.
    premap_file: str = ""
    premap_name: str = "v1"
    # "premap_only": publish map_frame -> premap_frame; "relocalization_module": premap_world_frame -> both frames
    premap_tf_mode: str = "premap_only"
    premap_frame: str = ""  # "" = map/<premap_name>
    premap_world_frame: str = "world"
    # the chance a placement is right before it is accepted (0 = closure_gnc_inlier_probability)
    relocalization_accept_probability: float = 0.0
    # how far apart (m) the fits and tag sightings that place a premap must be (0 = the scans' mean reach)
    relocalization_separation_m: float = 0.0
    # place the premap on one confident piece of evidence (fits from one spot); default off: separated evidence decides
    relocalization_instant: bool = False
    # with relocalization_instant: a premap named location ("" = anywhere) the robot must be within this many meters of
    relocalization_start_location: str = ""
    relocalization_start_radius_m: float = 0.0

    # Keyframe detection
    keyframe_min_rotation_degrees: float = 10.0
    keyframe_min_distance_meters: float = 0.5

    # Loop closure knobs
    closure_search_radius: float = 3.0
    # closure ICP minimises gaps along surface normals (point-to-plane); False = point-to-point
    closure_icp_point_to_plane: bool = True
    # single-scan ICP target voxel (m, 0 = full): coarser is faster; keep r / sqrt(12) below the closure accuracy you need
    closure_icp_target_resolution_m: float = 0.15
    # stop single-scan ICP once its inliers' mean squared distance can no longer pass the fitness gate
    closure_icp_early_stop: bool = True
    # drop points a scan re-sends from the previous scan (Go2 L1 republishes its last seconds)
    drop_reseen_points: bool = True
    # min points per keyframe cloud; a due keyframe aggregates scans until reached (0 = off)
    auto_aggregate_cloud_size: int = 2000
    # target submap half range = ceil(source clouds x (1 + extra_fraction)) + extra_keyframes
    closure_target_extra_fraction: float = 0.3
    closure_target_extra_keyframes: int = 3
    submap_resolution: float = 0.1
    # min occupied Scan-Context cells (0 = off)
    closure_min_occupancy: int = 80

    # the scan_context module's num_rings, num_sectors and top_k (keep them equal)
    scan_context_num_rings: int = 20
    scan_context_num_sectors: int = 60
    scan_context_top_k: int = 10
    # a scan's reach (pressure sensor range, extension spacing) holds this share of its points
    scan_reach_share: float = 0.95
    # recompute the loop-overlap pressure every this-many-th scan if the graph changed (0 = never)
    pressure_check_frequency: int = 5
    # display-only soft_pressure is 50% at this log10 loop hazard, log-compressed to 0% soft_pressure_decades below
    soft_pressure_half_log10_hazard: float = -0.5
    soft_pressure_decades: float = 100.0
    # reduced pose graph for very long runs: old localized keyframes ride a kept keyframe of the same place
    graph_simplify: bool = False
    graph_simplify_frontier_keyframes: int = 1000
    # a keyframe revisits a place only if the kept keyframe there is at least this many keyframes older
    graph_simplify_pass_gap_keyframes: int = 200
    graph_simplify_place_radius_m: float = 1.0
    graph_simplify_localized_keyframes: int = 50
    graph_simplify_closures_per_pair: int = 1
    # one sd of how far a removed keyframe's frozen offset may be off: edges and closures through one carry this much more variance
    graph_simplify_offset_sd_m: float = 0.05
    graph_simplify_offset_sd_rad: float = 0.005
    # odometry folds between consecutive kept keyframes (else it follows the nodes removed keyframes ride)
    graph_simplify_chain_odometry: bool = True
    # past this much folded odometry (m) the walk rides the current place's node instead
    graph_simplify_chain_fold_max_m: float = 30.0

    # k (> 0) in the yank gate: confidence must clear 1 - exp(-z^2/2k^2), z = yank in predicted std devs (1 = covariances as stated)
    closure_yank_gate_width: float = 1.0
    # higher means more loops get past the yank gate (how many times the stated odometry error the drift may be; 1 = trust it)
    yank_slack: float = 1.0
    # skip an extension candidate a full stack of scans could not carry
    closure_extension_skip_unreachable: bool = True
    # how far apart (m) two fits of one place may land and still agree: sqrt(0.15), 0.0.6's ICP pairing distance
    closure_agreement_ruler_m: float = math.sqrt(0.15)
    # evidence / required (yank units): <= barely_fail reject, >= barely_pass accept, else extend (fail < 1 < pass)
    barely_fail_uncertainty_range: float = 0.05
    barely_pass_uncertainty_range: float = 3.0
    # judge the last scan reach of travel's loops as one hypothesis, so agreeing ones the yank gate rejects reach GNC; off saves compute
    closure_commonality: bool = True
    # fast path: a small loop's stretch is re-solved on its own as soon as it is committed, de-drifting the map before the next full solve lands
    solve_zip: bool = True
    # uncertainty range narrows over extension steps, slowed by 1 / (1 - pressure)^this
    decisive_pressure_rate: float = 1.0
    # odometry distance between an extension's source clouds, as a fraction of mean scan reach
    extension_cloud_spacing: float = 0.25
    # seed a solve from the accepted graph (when it fits)
    solve_seed_from_accepted: bool = True
    # threads per solve factorization (1 = sequential; parallel made a huge_l1 solve 6x slower)
    solve_factorization_threads: int = 1
    # Levenberg-Marquardt stops when a step lowers the cost by <= this x (cost + 1) (GTSAM's default; 0.0.6's value)
    solve_lm_relative_error_tolerance: float = 1e-5
    # Levenberg-Marquardt iteration limit per call (0.0.6's value); reaching it reports not converged
    solve_lm_max_iterations: int = 100
    # closure search pipeline: SC buffer (most similar first) -> fast-match workers -> verification buffer -> workers
    fast_match_workers: int = 2
    sc_buffer_size: int = 4
    verification_workers: int = 2
    verification_buffer_slots: int = 2
    # recent speed = median over the newest this many distinct-pose steps
    solve_speed_window_poses: int = 500
    # re-check a weak match on the last 2, 4, 8, ... (up to this many) keyframes (0 = off)
    closure_extended_icp_max_keyframes: int = 16
    # least source clouds an extended candidate is budgeted (the single scan plus one); raise to always extend further
    closure_extended_icp_min_keyframes: int = 2
    # extension rounds: gap between consecutive rounds' placements, in same-place rulers (m), counted at most this; a failed fit counts as it
    extension_round_landing_gap_cap: float = 5.0
    # evidence (yank units) a round adds when it lands where the last did, times 1 - gap^2; higher trusts repeat landings more
    extension_round_same_landing_score: float = 1.5
    # closure likelihood ratio ignores source points no target scan saw
    closure_likelihood_visibility: bool = True
    # points per cloud the likelihood's width is measured on: error ~1.25/sqrt(this) of the spread, compute linear in it
    closure_likelihood_width_samples: int = 500
    # learn the odometry noise scale from kept closures (max likelihood)
    learned_odometry_error_estimate_from_closures: bool = True
    # noise learner reads only pairwise-consistent (PCM core) kept closures
    odometry_error_estimate_evidence_core: bool = True
    # random probes estimating that evidence's trace (Hutchinson): error ~ sqrt(2 / this), compute linear in it
    odometry_error_estimate_trace_probes: int = 32
    # "scan_context" = place recognition proposes closures; "inputs_only" = odometry plus external inputs (landmarks seed ICP)
    closure_sources: str = "scan_context"
    # with inputs_only: run that landmark-seeded ICP closure (false = landmarks and world positions alone)
    landmark_closure_icp: bool = True
    # 2D graph: x, y, yaw only (z, roll, pitch held at 0, clouds levelled), for ground robots
    planar_pose_graph: bool = False
    # a world-position frame's yaw is fitted only once the points' spread sd passes this x their noise sd; lower fits from closer points
    world_position_yaw_min_spread_over_noise: float = 2.0
    # max points per k-d tree leaf: a speed knob only (nearest neighbours are exact at any size)
    kd_tree_leaf_points: int = 16
    # record each closure fit's structure (occupied cells, residual correlogram) in the diagnostics; costs time, for studying point-error correlation
    fit_structure_diagnostics: bool = False
    # inliers a fit-structure correlogram samples (all pairs among them): more is steadier but costs pairs squared
    fit_structure_correlogram_sample: int = 512
    # correlation lengths a fit structure measures (the inlier cell times 1, 2, 4, ...): more reaches longer correlations
    fit_structure_ladder_steps: int = 5
    # closure ICP iteration cap, a compute budget per fit
    closure_icp_max_iterations: int = 50

    # GNC: the chance a closure whose error matches its fit's covariance stays in (sets the chi-squared cutoff)
    closure_gnc_inlier_probability: float = 0.95
    # the prior chance a landmark sighting is real, for one whose sender leaves inlier_probability unset
    landmark_inlier_probability: float = 0.9999
    # graph change heat: a solve reaches the map only while (published-pose jump m) x heat < limit; heat decays per scan
    graph_change_heat_limit_m2: float = 100.0
    graph_change_heat_decay_per_scan: float = 0.99
    # GNC rounds: "rc4" = warm-start, lower-cost of two final solves wins; "gtsam" = every round from the start (GncOptimizer)
    gnc_bent_state_handling: str = "rc4"

    # reject closures the graph is already surer of than ICP
    closure_uninformative_gate: bool = True
    # robot/sensor-specific overrides (Rust RobotCalibration): odometry_error_estimate, lidar_range; set per robot
    robot_calibration: dict[str, Any] = Field(default_factory=dict)
    # odometry error estimate follows the lidar range (L1..Mid-360); None = on unless an estimate is given
    odometry_error_estimate_from_lidar_range: bool | None = None
    # loops' worth of evidence the stated estimate counts as in the learner (0 = closures alone, inf = never learn)
    learned_odometry_error_estimate_stiffness: float = 10.0

    # loop_closure_event only once a keyframe moved this far (m; default = the ray tracer's reform min_shift_m) or turned this much (rad) since last sent
    event_min_shift_m: float = 0.04
    event_min_turn_rad: float = 0.004

    # depth of each scan queue: waiting for tf drops the oldest, waiting for the solver keeps only the newest (<= 0 = unbounded)
    max_scan_queue: int = 5
    # rayon threads for closure search and solves (0 = every core)
    worker_threads: int = 0
    # a scan's tf wait warns after this many seconds, and tf warnings repeat at most this often
    tf_wait_warning_interval_s: float = 10.0

    @model_validator(mode="after")
    def _odometry_error_estimate(self) -> PGOConfig:
        stated = dict(self.robot_calibration.get("odometry_error_estimate") or {})
        if self.odometry_error_estimate_from_lidar_range is None:
            self.odometry_error_estimate_from_lidar_range = not stated
        self.robot_calibration = {
            **self.robot_calibration,
            "odometry_error_estimate": {**MID360_ODOMETRY_ERROR_ESTIMATE, **stated},
        }
        return self


class GscPGO(NativeModule):
    """Pose graph optimization with loop closure (Rust)."""

    config: PGOConfig

    # any frame tf connects to body_frame
    cloud: In[PointCloud2]
    # optional: a sensor's position in a fixed world frame (GPS, mocap); frame_id = world, child_frame_id = mount
    coordinate_factor: In[Odometry]
    # optional: landmark sightings (AprilTags); a repeated constraint_instance_id replaces that sighting
    landmark_factor: In[LocationConstraint]
    # a place-recognition source's matches per keyframe (the scan_context module)
    closure_candidate: In[ClosureCandidate]
    # any message asks for the premap's place-recognition clouds again (a source that started after GSC)
    premap_request: In[Bool]
    # optional: any message asks for one pose_graph publish (for rendering); pose_graph is not sent otherwise
    pose_graph_request: In[Bool]
    corrected_odometry: Out[Odometry]
    # in: odom_frame -> body_frame and the scans' frames; out: the map_frame -> odom_frame correction, identity until the first one
    tf: IO[TFMessage]
    # on each pose_graph_request, every keyframe at its current pose (index = node id, stamped with its time)
    pose_graph: Out[Path]
    # the new keyframes: node id, time, raw odometry pose and its scans' bounding box
    new_keyframe: Out[KeyframeArray]
    # per new keyframe: its cloud in body_frame as it arrived, stamped with its time (what place recognition indexes)
    keyframe_cloud: Out[PointCloud2]
    # at startup and per premap_request: how many premap_keyframe_cloud messages follow (0 = no premap)
    premap_keyframe_count: Out[Int32]
    # then each premap keyframe's place-recognition cloud in body_frame, stamped with its time (no points = no cloud)
    premap_keyframe_cloud: Out[PointCloud2]
    # the premap's named locations bent with the map, in the premap frame (PremapModule's form), when its poses change
    named_locations: Out[InteractiveMarkerUpdate]
    # the loop-overlap pressure (unresolved-loop probability) each time it changes; scan_context sizes its look-alike walks by it
    pressure: Out[Float32]
    # per solve that moved keyframes: each one's pose before, delta (after = delta * before) and closed_with
    loop_closure_event: Out[LoopClosureEvent]
    # closure candidate lifecycle events, for drawing closure edges
    closure_edges: Out[ClosureEdgeArray]
    # JSON lines tagged "kind" (pressure, closure, keyframe, solve, odometry_drift) and "ts"
    debug_log: Out[String]

# Copyright 2025-2026 Dimensional Inc.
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

"""SONIC (GEAR-SONIC) inference pipeline, simulator-agnostic.

Planner (10 Hz, background thread) -> Encoder (50 Hz) -> Decoder (50 Hz)
producing 29 joint position targets. Ported from the Matrix project's
parity-verified reimplementation of NVIDIA's C++ reference
(GR00T-WholeBodyControl/gear_sonic_deploy/.../g1_deploy_onnx_ref.cpp);
all observation layouts, joint orderings, gains, and the encoder-injection
rule match that reference. See sonic-notebook/DECISIONS.md D3: upper-body
targets enter ONLY through the encoder observation - never override the
decoder's output.

This module has no DimOS or simulator dependencies: callers feed joint
state (DDS/MuJoCo order), an IMU quaternion (w,x,y,z), and body-frame
angular velocity; ``step()`` returns 29 position targets in DDS order.
"""

from __future__ import annotations

from collections import deque
from concurrent.futures import Future, ThreadPoolExecutor, wait
import math
from pathlib import Path
import time
from typing import Any, cast

import numpy as np
from numpy.typing import NDArray
import onnxruntime as ort  # type: ignore[import-untyped]

from dimos.control.sonic.motion_planner import (
    planner_inputs,
    quat_lerp as _quat_lerp,
    resample_qpos,
    validate_planner_result,
)
from dimos.control.sonic.sonic_onnx_runtime import (
    create_sonic_session,
    prepare_sonic_onnx_runtime,
)
from dimos.control.sonic.streamed_motion import (
    StreamedMotion,
    StreamedMotionMerger,
)
from dimos.robot.unitree.g1.control_safety import G1ControlError
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

PLANNER_TIMEOUT_SECONDS = 1.0

# Motor constants (policy_parameters.hpp)

ARMATURE_5020 = 0.003609725
ARMATURE_7520_14 = 0.010177520
ARMATURE_7520_22 = 0.025101925
ARMATURE_4010 = 0.00425

NATURAL_FREQ = 10 * 2 * math.pi
DAMPING_RATIO = 2.0

STIFFNESS_5020 = ARMATURE_5020 * NATURAL_FREQ**2
STIFFNESS_7520_14 = ARMATURE_7520_14 * NATURAL_FREQ**2
STIFFNESS_7520_22 = ARMATURE_7520_22 * NATURAL_FREQ**2
STIFFNESS_4010 = ARMATURE_4010 * NATURAL_FREQ**2

DAMPING_5020 = 2.0 * DAMPING_RATIO * ARMATURE_5020 * NATURAL_FREQ
DAMPING_7520_14 = 2.0 * DAMPING_RATIO * ARMATURE_7520_14 * NATURAL_FREQ
DAMPING_7520_22 = 2.0 * DAMPING_RATIO * ARMATURE_7520_22 * NATURAL_FREQ
DAMPING_4010 = 2.0 * DAMPING_RATIO * ARMATURE_4010 * NATURAL_FREQ

EFFORT_5020 = 25.0
EFFORT_7520_14 = 88.0
EFFORT_7520_22 = 139.0
EFFORT_4010 = 5.0

# PD gains in DDS/MuJoCo joint order, matching the C++ kps/kds arrays
# exactly - including the x2 on ankles and waist roll/pitch. The policy
# was trained against these; the blueprint must pass them as wb_config.
_KP_LEG = [
    STIFFNESS_7520_22,
    STIFFNESS_7520_22,
    STIFFNESS_7520_14,
    STIFFNESS_7520_22,
    2.0 * STIFFNESS_5020,
    2.0 * STIFFNESS_5020,
]
_KD_LEG = [
    DAMPING_7520_22,
    DAMPING_7520_22,
    DAMPING_7520_14,
    DAMPING_7520_22,
    2.0 * DAMPING_5020,
    2.0 * DAMPING_5020,
]
_KP_ARM = [
    STIFFNESS_5020,
    STIFFNESS_5020,
    STIFFNESS_5020,
    STIFFNESS_5020,
    STIFFNESS_5020,
    STIFFNESS_4010,
    STIFFNESS_4010,
]
_KD_ARM = [
    DAMPING_5020,
    DAMPING_5020,
    DAMPING_5020,
    DAMPING_5020,
    DAMPING_5020,
    DAMPING_4010,
    DAMPING_4010,
]
SONIC_KP: list[float] = [
    *_KP_LEG,
    *_KP_LEG,
    STIFFNESS_7520_14,
    2.0 * STIFFNESS_5020,
    2.0 * STIFFNESS_5020,  # waist
    *_KP_ARM,
    *_KP_ARM,
]
SONIC_KD: list[float] = [
    *_KD_LEG,
    *_KD_LEG,
    DAMPING_7520_14,
    2.0 * DAMPING_5020,
    2.0 * DAMPING_5020,  # waist
    *_KD_ARM,
    *_KD_ARM,
]

# Joint orderings. "DDS order" here equals the MuJoCo order used across
# DimOS G1 code (legs L/R, waist, arms L/R). "ONNX order" is SONIC's
# interleaved left/right BFS training order.

NUM_JOINTS = 29
HISTORY_LEN = 10
ENCODER_OBS_DIM = 1751
ENCODER_REFERENCE_FRAMES = 10
ENCODER_FRAME_STRIDE = 5
SMPL_REFERENCE_FRAMES = 10


# ONNX index -> DDS index (isaaclab_to_mujoco in the C++)
ONNX_TO_DDS = np.array(
    [
        0,
        6,
        12,
        1,
        7,
        13,
        2,
        8,
        14,
        3,
        9,
        15,
        22,
        4,
        10,
        16,
        23,
        5,
        11,
        17,
        24,
        18,
        25,
        19,
        26,
        20,
        27,
        21,
        28,
    ],
    dtype=np.intp,
)
# DDS index -> ONNX index (mujoco_to_isaaclab in the C++)
DDS_TO_ONNX = np.array(
    [
        0,
        3,
        6,
        9,
        13,
        17,
        1,
        4,
        7,
        10,
        14,
        18,
        2,
        5,
        8,
        11,
        15,
        19,
        21,
        23,
        25,
        27,
        12,
        16,
        20,
        22,
        24,
        26,
        28,
    ],
    dtype=np.intp,
)

DEFAULT_ANGLES_DDS = np.array(
    [
        -0.312,
        0.0,
        0.0,
        0.669,
        -0.363,
        0.0,
        -0.312,
        0.0,
        0.0,
        0.669,
        -0.363,
        0.0,
        0.0,
        0.0,
        0.0,
        0.2,
        0.2,
        0.0,
        0.6,
        0.0,
        0.0,
        0.0,
        0.2,
        -0.2,
        0.0,
        0.6,
        0.0,
        0.0,
        0.0,
    ],
    dtype=np.float32,
)

_SCALE_LEG = [
    0.25 * EFFORT_7520_22 / STIFFNESS_7520_22,
    0.25 * EFFORT_7520_22 / STIFFNESS_7520_22,
    0.25 * EFFORT_7520_14 / STIFFNESS_7520_14,
    0.25 * EFFORT_7520_22 / STIFFNESS_7520_22,
    0.25 * EFFORT_5020 / STIFFNESS_5020,
    0.25 * EFFORT_5020 / STIFFNESS_5020,
]
_SCALE_ARM = [
    0.25 * EFFORT_5020 / STIFFNESS_5020,
    0.25 * EFFORT_5020 / STIFFNESS_5020,
    0.25 * EFFORT_5020 / STIFFNESS_5020,
    0.25 * EFFORT_5020 / STIFFNESS_5020,
    0.25 * EFFORT_5020 / STIFFNESS_5020,
    0.25 * EFFORT_4010 / STIFFNESS_4010,
    0.25 * EFFORT_4010 / STIFFNESS_4010,
]
ACTION_SCALE_DDS = np.array(
    [
        *_SCALE_LEG,
        *_SCALE_LEG,
        0.25 * EFFORT_7520_14 / STIFFNESS_7520_14,
        0.25 * EFFORT_5020 / STIFFNESS_5020,
        0.25 * EFFORT_5020 / STIFFNESS_5020,
        *_SCALE_ARM,
        *_SCALE_ARM,
    ],
    dtype=np.float32,
)

DEFAULT_ANGLES_ONNX = DEFAULT_ANGLES_DDS[ONNX_TO_DDS]
ACTION_SCALE_ONNX = ACTION_SCALE_DDS[ONNX_TO_DDS]

# 6 wrist joints in ONNX order (wrist_joint_isaaclab_order_in_isaaclab_index)
WRIST_ONNX_INDICES = np.array([23, 24, 25, 26, 27, 28], dtype=np.intp)

# Encoder observation offsets for the SMPL (mode 2) fields
# Teleop (encoder mode 1) fields. Lowerbody gather uses MUJOCO-order indices
# into the IsaacLab-order joint array (policy_parameters.hpp
# lower_body_joint_mujoco_order_in_isaaclab_index) - NOT the sorted variant.
LOWER_BODY_MJC_IN_ONNX = np.array([0, 3, 6, 9, 13, 17, 1, 4, 7, 10, 14, 18], dtype=np.intp)
VR_STALE_SEC = 0.5  # hold-last window; stale -> revert to planner obs (mode 0)


# 14 arm joints (no waist) in ONNX-order indices, matching DDS indices 15..28.
ARM_ONNX_INDICES = DDS_TO_ONNX[15:29]

# 17 upper-body joints (waist + arms) in ONNX-order indices, matching the
# C++ upper_body_joint_isaaclab_order_in_isaaclab_index.
UPPER_BODY_ONNX_INDICES = np.array(
    [2, 5, 8, 11, 12, 15, 16, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28],
    dtype=np.intp,
)

# Encoder observation layout - SONIC v1.1 (sonic_v1_1/observation_config.yaml;
# offsets verified against the C++ observation registry). 1751 = 4 (mode) +
# 290 (joint pos) + 290 (joint vel) + 60 (anchor hist) + 6 (anchor single) +
# 120 (lowerbody pos) + 120 (lowerbody vel) + 9 (vr pos) + 12 (vr orn) +
# 720 (smpl joints) + 60 (smpl anchor) + 60 (wrists). Anchor orientations
# are heading-normalized (C++ orientation_mode 1 - left quat is the robot's
# heading, not the full base quat).

ENCODER_TOKEN_DIM = 64
DECODER_OBS_DIM = 994

ANCHOR_HIST_OFFSET = 584  # motion_anchor_orientation_heading_10frame_step5: 60
ANCHOR_SINGLE_OFFSET = 644  # motion_anchor_orientation_heading: 6
LOWERBODY_POS_OFFSET = 650  # motion_joint_positions_lowerbody_10frame_step5: 120
LOWERBODY_VEL_OFFSET = 770  # motion_joint_velocities_lowerbody_10frame_step5: 120
VR_POS_OFFSET = 890  # vr_3point_local_target: 9
VR_ORN_OFFSET = 899  # vr_3point_local_orn_target: 12
SMPL_JOINTS_OFFSET = 911  # smpl_joints_10frame_step1: 720
SMPL_ANCHOR_OFFSET = SMPL_JOINTS_OFFSET + SMPL_REFERENCE_FRAMES * 72
WRISTS_OFFSET = SMPL_ANCHOR_OFFSET + SMPL_REFERENCE_FRAMES * 6

DEFAULT_HEIGHT = 0.788740
POLICY_DT = 0.02
# Encoder reads 10 future frames at stride 5 (+45 frames = 0.90 s) from a ~70-frame
# planner trajectory. Replanning at 0.5 s (25 frames) keeps all 10 future frames
# inside live motion instead of clamping flat at the terminal pose every second.
REPLAN_INTERVAL_DEFAULT = 0.5
REPLAN_INTERVAL_RUNNING = 0.1
REPLAN_INTERVAL_TURNING = 0.25
REPLAN_INTERVAL_CRAWLING = 0.2  # C++ replan_interval_crawling_
# NVIDIA gamepad_manager.hpp uses 0.4 m/s fixed for SLOW_WALK. Reversing at 0.30 m/s
# collapses foot clearance (~3 cm) and stalls under real floor friction; a 0.38 m/s
# floor restores symmetric ~7.5 cm swing clearance without disturbing forward scaling.
BACKWARD_SLOW_WALK_MIN_VEL = 0.38
MAX_HEADING_LEAD_RAD = 0.85  # ~49 deg max lead ahead of measured pelvis yaw while turning
HEADING_DRIFT_REANCHOR_RAD = 0.35  # re-sync planner frame when gantry/slip causes >20 deg drift
HEADING_RELEASE_DEADBAND_RAD = 0.15  # snap leftover turn lead (>~9 deg) to actual yaw on release
BLEND_FRAMES = 8
# On slow embedded planners (e.g. Jetson ORT ~100-170 ms), rate-limit non-urgent
# analog-stick velocity refinements so continuous 50 Hz joystick modulation does
# not saturate the planner worker at 100% duty cycle or stack overlapping blends.
# Mode transitions, start/stop, reversals, and large velocity jumps still replan
# immediately with zero cooldown.
SLOW_PLANNER_THRESHOLD_MS = 40.0
MAX_VELOCITY_REPLAN_COOLDOWN_S = 0.30
URGENT_LINEAR_VELOCITY_DELTA = 0.25
URGENT_YAW_RATE_DELTA = 0.40
LOOK_AHEAD_FRAMES = 2
MAX_LOOK_AHEAD_FRAMES = 10

_IDENTITY_6D = np.array([1.0, 0.0, 0.0, 1.0, 0.0, 0.0], dtype=np.float32)

# Selectable LocomotionMode IDs from localmotion_kplanner.hpp. NVIDIA omits
# lying-face-down (7) from its motion menu pending a better motion.
LOCOMOTION_MODES: dict[str, int] = {
    "IDLE": 0,
    "SLOW_WALK": 1,
    "WALK": 2,
    "RUN": 3,
    "IDEL_SQUAT": 4,
    "IDEL_KNEEL_TWO_LEGS": 5,
    "IDEL_KNEEL": 6,
    "CRAWLING": 8,
    "IDEL_BOXING": 9,
    "WALK_BOXING": 10,
    "LEFT_PUNCH": 11,
    "RIGHT_PUNCH": 12,
    "RANDOM_PUNCH": 13,
    "ELBOW_CRAWLING": 14,
    "LEFT_HOOK": 15,
    "RIGHT_HOOK": 16,
    "FORWARD_JUMP": 17,
    "STEALTH_WALK": 18,
    "INJURED_WALK": 19,
    "LEDGE_WALKING": 20,
    "OBJECT_CARRYING": 21,
    "STEALTH_WALK_2": 22,
    "HAPPY_DANCE_WALK": 23,
    "ZOMBIE_WALK": 24,
    "GUN_WALK": 25,
    "SCARE_WALK": 26,
}
STATIC_MODES = {0, 4, 5, 6, 7, 9}
STATIC_FLOOR_MODES = {4, 5, 6}
CRAWLING_MODES = {8, 14}

# Per-mode planner speed/height (gamepad_manager.hpp applySpeedAndHeight).
# Kneel/squat/crawl NEED the height command - with the -1 default the
# planner emits a floor-collapse descent instead of a supported kneel.
MODE_PLANNER_PARAMS: dict[int, tuple[float, float]] = {
    1: (0.4, -1.0),  # SLOW_WALK
    3: (1.5, -1.0),  # RUN
    4: (-1.0, 0.4),  # IDEL_SQUAT
    5: (-1.0, 0.4),  # IDEL_KNEEL_TWO_LEGS
    6: (-1.0, 0.4),  # IDEL_KNEEL
    8: (0.7, 0.4),  # CRAWLING
    9: (0.7, -1.0),  # IDEL_BOXING
    10: (0.7, -1.0),  # WALK_BOXING
    11: (0.7, -1.0),  # LEFT_PUNCH
    12: (0.7, -1.0),  # RIGHT_PUNCH
    13: (0.7, -1.0),  # RANDOM_PUNCH
    14: (0.7, 0.3),  # ELBOW_CRAWLING
    15: (0.7, -1.0),  # LEFT_HOOK
    16: (0.7, -1.0),  # RIGHT_HOOK
}

# Floor-posture ladders (C++ gamepad_manager staging): every deep posture is
# reached through KNEEL_TWO_LEGS, one rung per TRANSITION_DWELL_SEC.
TRANSITION_DWELL_SEC = 2.0
_KNEEL2, _KNEEL, _CRAWL, _ELBOW = 5, 6, 8, 14
_FLOOR_CHAINS: dict[int, list[int]] = {
    _KNEEL2: [_KNEEL2],
    _KNEEL: [_KNEEL2, _KNEEL],
    _CRAWL: [_KNEEL2, _CRAWL],
    _ELBOW: [_KNEEL2, _CRAWL, _ELBOW],
}


def _transition_stages(current: int, target: int) -> list[int]:
    """Mode sequence from ``current`` to ``target`` (target included last).

    Mirrors gamepad_manager.hpp: entering a floor posture descends the
    ladder (stand -> kneel -> crawl -> elbow), leaving one ascends it, and
    switching floor branches goes back through the shared rungs. Non-floor
    to non-floor transitions are direct, exactly like the C++.
    """
    cur_chain = _FLOOR_CHAINS.get(current)
    tgt_chain = _FLOOR_CHAINS.get(target)
    if cur_chain is None and tgt_chain is None:
        return [target]
    if cur_chain is None:
        assert tgt_chain is not None
        return list(tgt_chain)
    if tgt_chain is None:
        up = list(reversed(cur_chain[:-1]))
        return [*up, target]
    common = 0
    for a, b in zip(cur_chain, tgt_chain, strict=False):
        if a != b:
            break
        common += 1
    down = tgt_chain[common:]
    up = list(reversed(cur_chain[max(0, common - 1) : -1])) if common < len(cur_chain) else []
    stages = [*up, *down]
    return stages if stages else [target]


# Quaternion helpers ([w, x, y, z] convention throughout)


def _quat_conjugate(q: NDArray[Any]) -> NDArray[Any]:
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=np.float64)


def _quat_multiply(q1: NDArray[Any], q2: NDArray[Any]) -> NDArray[Any]:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=np.float64,
    )


def _quat_to_rotmat(q: NDArray[Any]) -> NDArray[Any]:
    w, x, y, z = np.asarray(q, dtype=np.float64)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n > 1e-10:
        w, x, y, z = w / n, x / n, y / n, z / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _rotmat_to_6d(rot: NDArray[Any]) -> NDArray[Any]:
    return np.array(
        [rot[0, 0], rot[0, 1], rot[1, 0], rot[1, 1], rot[2, 0], rot[2, 1]],
        dtype=np.float32,
    )


def _yaw_from_quat(q: NDArray[Any]) -> float:
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def heading_quat(q: NDArray[Any]) -> NDArray[np.float64]:
    """Extract world-Z twist heading quaternion (matches C++ calc_heading_quat_d)."""
    w, z = float(q[0]), float(q[3])
    norm = max(math.hypot(w, z), 1e-9)
    return np.array([w / norm, 0.0, 0.0, z / norm], dtype=np.float64)


def _calc_heading_quat_inv(q: NDArray[Any]) -> NDArray[Any]:
    h = heading_quat(q)
    return np.array([h[0], 0.0, 0.0, -h[3]], dtype=np.float64)


class _Trajectory:
    """50 Hz reference motion (joint data stored in ONNX order)."""

    __slots__ = ("joint_pos", "joint_vel", "num_frames", "root_pos", "root_quat")

    def __init__(self, max_frames: int) -> None:
        self.joint_pos = np.zeros((max_frames, NUM_JOINTS), dtype=np.float32)
        self.joint_vel = np.zeros((max_frames, NUM_JOINTS), dtype=np.float32)
        self.root_pos = np.zeros((max_frames, 3), dtype=np.float32)
        self.root_quat = np.zeros((max_frames, 4), dtype=np.float32)
        self.root_quat[:, 0] = 1.0
        self.num_frames = 0


class SonicPipeline:
    """Planner -> encoder -> decoder pipeline over ONNX Runtime.

    Callers drive it at 50 Hz via :meth:`step`. The planner runs on a
    single background worker so ``step()`` never blocks on the 774 MB
    planner model.
    """

    def __init__(
        self,
        encoder_path: str | Path,
        decoder_path: str | Path,
        planner_path: str | Path,
        *,
        cpu_simulation: bool = False,
    ) -> None:
        if not cpu_simulation:
            prepare_sonic_onnx_runtime()
        self._encoder = create_sonic_session(
            "encoder", encoder_path, allow_cpu_shape_ops=False, cpu_simulation=cpu_simulation
        )
        self._decoder = create_sonic_session(
            "decoder", decoder_path, allow_cpu_shape_ops=False, cpu_simulation=cpu_simulation
        )
        # The released planner contains a small set of shape/index operators
        # unsupported by ORT 1.20's CUDA EP. sonic-doctor profiles and audits
        # that partition before hardware use; the neural planner remains CUDA.
        self._planner = create_sonic_session(
            "planner", planner_path, allow_cpu_shape_ops=True, cpu_simulation=cpu_simulation
        )
        self._encoder_input = self._encoder.get_inputs()[0].name
        self._decoder_input = self._decoder.get_inputs()[0].name
        # Fail loudly on a mismatched checkpoint (e.g. the pre-v1.1 release,
        # whose encoder takes 1762 floats and a different field layout).
        enc_dim = int(cast("int", self._encoder.get_inputs()[0].shape[-1]))
        if enc_dim != ENCODER_OBS_DIM:
            raise ValueError(
                f"SONIC v1.1 encoder obs dim {enc_dim} != {ENCODER_OBS_DIM}; "
                "use the NVIDIA sonic_v1_1 encoder, decoder, and observation config"
            )
        decoder_dim = int(cast("int", self._decoder.get_inputs()[0].shape[-1]))
        if decoder_dim != DECODER_OBS_DIM:
            raise ValueError(f"SONIC v1.1 decoder obs dim {decoder_dim} != {DECODER_OBS_DIM}")
        logger.info(
            "SonicPipeline models loaded",
            sonic_pipeline="sonic-v1.1",
            onnxruntime_version=getattr(ort, "__version__", "unknown"),
            encoder_providers=self._encoder.get_providers(),
            decoder_providers=self._decoder.get_providers(),
            planner_providers=self._planner.get_providers(),
        )

        self._standing_token = self._build_standing_token()

        self._his_ang_vel = np.zeros((HISTORY_LEN, 3), dtype=np.float32)
        self._his_joint_pos = np.zeros((HISTORY_LEN, NUM_JOINTS), dtype=np.float32)
        self._his_joint_vel = np.zeros((HISTORY_LEN, NUM_JOINTS), dtype=np.float32)
        self._his_action = np.zeros((HISTORY_LEN, NUM_JOINTS), dtype=np.float32)
        self._his_gravity = np.zeros((HISTORY_LEN, 3), dtype=np.float32)
        self._history_ptr = 0
        self._last_action = np.zeros(NUM_JOINTS, dtype=np.float32)
        self._obs_buffer = np.zeros(DECODER_OBS_DIM, dtype=np.float32)
        self._encoder_durations_ms: deque[float] = deque(maxlen=250)
        self._decoder_durations_ms: deque[float] = deque(maxlen=250)
        self._planner_durations_ms: deque[float] = deque(maxlen=50)
        self._planner_cold_start_ms = 0.0

        self._trajectory: _Trajectory | None = None
        self._traj_frame = 0
        self._heading_delta_quat = np.array([1, 0, 0, 0], dtype=np.float64)
        self._heading_initialized = False

        self._planner_executor = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix="sonic-planner"
        )
        self._planner_closed = False
        self._planner_future: Future[list[Any]] | None = None
        self._discard_planner_result = False
        self._planner_generation_frame: int | None = None
        self._planner_started_at: float | None = None
        self._replan_timer = 0.0
        self._needs_replan = True
        self._velocity_replan_pending = False
        self._step_count = 0

        # Commands
        self._vx = 0.0
        self._vy = 0.0
        self._yaw_rate = 0.0
        self._was_turning = False
        self._desired_heading: float | None = None
        self._last_planned_velocity = (0.0, 0.0, 0.0)
        self._height_cmd = -1.0  # -1 = mode default
        self._mode_override = LOCOMOTION_MODES["SLOW_WALK"]
        self._mode_queue: list[int] = []
        self._mode_dwell = 0.0
        self._upper_targets_dds = DEFAULT_ANGLES_DDS[15:].copy()
        self._upper_relative_to_plan = False

        # Latest robot state fed by step() (for planner input building)
        self._cur_quat = np.array([1, 0, 0, 0], dtype=np.float64)
        self._cur_q_dds = DEFAULT_ANGLES_DDS.copy()
        self._nan_reported = 0
        self._last_targets_dds = DEFAULT_ANGLES_DDS.copy()

        # Streamed reference motion (pose messages via apply_pose_message)
        self._merger = StreamedMotionMerger()
        self._streamed: StreamedMotion | None = None
        self._streamed_frame = 0
        self._use_stream = False
        self._last_reference_token: NDArray[Any] | None = None
        self._transition_from: NDArray[Any] | None = None
        self._transition_tick = self._transition_ticks = 0
        self._planner_return_seconds: float | None = None
        # Direct planner command (set_planner_command); None -> twist-derived
        self._planner_cmd: dict[str, Any] | None = None
        self._upper_vel_dds: NDArray[Any] | None = None
        # Wire-order (17: waist + arms) upper-body buffers; take precedence
        # over the DDS-14 arm API when set
        self._ub17_pos: NDArray[Any] | None = None
        self._ub17_vel: NDArray[Any] | None = None
        self._ub17_standing_base: bool = False
        # VR 3-point teleop (encoder mode 1). Root-relative, sender-normalized:
        # positions [L wrist, R wrist, head] xyz; orientations 3x quat wxyz.
        self._vr_pos: NDArray[Any] | None = None
        self._vr_orn: NDArray[Any] | None = None
        self._vr_time = 0.0
        self._warm_planner()

    # -- commands ---------------------------------------------------------

    @property
    def target_mode(self) -> int:
        """Final mode after any pending staged transition."""
        return self._mode_queue[-1] if self._mode_queue else self._mode_override

    @property
    def planner_yaw_offset(self) -> float:
        """Heading of the velocity input frame relative to the measured pelvis."""
        if self._desired_heading is None:
            return 0.0
        return self._desired_heading - _yaw_from_quat(self._cur_quat)

    @property
    def planner_posture(self) -> NDArray[np.float32] | None:
        """Current unedited motion reference in G1 motor order."""
        plan = self._trajectory
        if plan is None or not plan.num_frames:
            return None
        return cast(
            "NDArray[np.float32]",
            plan.joint_pos[min(self._traj_frame, plan.num_frames - 1), DDS_TO_ONNX],
        )

    def begin_drive(self) -> None:
        """Start a manual drive from rest in the next measured pelvis heading.

        Keep the trajectory alignment and its history. Repeated twist messages
        and changes of direction must preserve accumulated steering.
        """
        if self._vx == self._vy == self._yaw_rate == 0.0:
            self._desired_heading = None
            self._needs_replan = True

    def set_velocity(self, vx: float, vy: float, wz: float) -> None:
        """Set forward/left speed about the desired heading and yaw rate in rad/s."""
        previous_speed = math.hypot(self._vx, self._vy)
        previous_mode = self._locomotion_mode(previous_speed)
        speed = math.hypot(vx, vy)
        mode = self._locomotion_mode(speed)
        crawl_started_or_stopped = mode in CRAWLING_MODES and (speed > 0.05) != (
            previous_speed > 0.05
        )
        yaw_started_or_stopped = (wz == 0.0) != (self._yaw_rate == 0.0)
        self._vx, self._vy, self._yaw_rate = vx, vy, wz
        planned_vx, planned_vy, planned_wz = self._last_planned_velocity
        dvx = abs(vx - planned_vx)
        dvy = abs(vy - planned_vy)
        dwz = abs(wz - planned_wz)
        reversed_axis = (
            (vx * planned_vx < 0.0 and max(abs(vx), abs(planned_vx)) > 0.05)
            or (vy * planned_vy < 0.0 and max(abs(vy), abs(planned_vy)) > 0.05)
            or (wz * planned_wz < 0.0 and max(abs(wz), abs(planned_wz)) > 0.1)
        )
        if (
            yaw_started_or_stopped
            or crawl_started_or_stopped
            or previous_mode != mode
            or reversed_axis
            or dvx > URGENT_LINEAR_VELOCITY_DELTA
            or dvy > URGENT_LINEAR_VELOCITY_DELTA
            or dwz > URGENT_YAW_RATE_DELTA
        ):
            self._needs_replan = True
            self._velocity_replan_pending = False
        elif dvx > 0.05 or dvy > 0.05 or dwz > 0.1:
            self._velocity_replan_pending = True

    def set_mode(self, mode: int | str | None) -> int:
        """Select a LocomotionMode (int or name); None restores SLOW_WALK.

        Floor postures are STAGED like the C++ gamepad manager
        (gamepad_manager.hpp): entering crawling kneels first, elbow
        crawling passes through crawling, and exits reverse the ladder -
        each stage holding TRANSITION_DWELL_SEC before the next. Jumping
        straight from a standing/walking context into a deep floor mode
        makes the planner emit a violent drop that the policy tracks into
        a crash. The staged target applies immediately; the remaining
        stages advance from step()."""
        if isinstance(mode, str):
            mode = mode.upper()
        if mode in ("IDEL_LYING_FACE_DOWN", 7):
            raise ValueError(
                "lying-face-down mode (7) is unavailable: NVIDIA excludes it "
                "from its selectable motions pending a better motion"
            )
        if isinstance(mode, str):
            mode = LOCOMOTION_MODES[mode]
        if mode is not None and not 0 <= int(mode) <= 26:
            raise ValueError(f"locomotion mode out of range: {mode}")
        target = LOCOMOTION_MODES["SLOW_WALK"] if mode is None else int(mode)
        if target == self.target_mode:
            return target
        stages = _transition_stages(self._mode_override, target)
        if self._mode_queue:
            # Finish the current dwell even when its final target changes.
            self._mode_queue = stages
            return target
        self._mode_queue = stages[1:]
        self._mode_dwell = 0.0
        first = stages[0]
        if first != self._mode_override:
            self._needs_replan = True
        self._mode_override = first
        return target

    def set_base_height(self, height: float) -> None:
        if abs(height - self._height_cmd) > 0.01:
            self._needs_replan = True
        self._height_cmd = float(height)

    def set_upper_body(
        self,
        targets_dds_14: NDArray[Any],
        velocities_dds_14: NDArray[Any] | None = None,
        *,
        relative_to_plan: bool = False,
    ) -> None:
        """Set absolute arm targets or offsets to the planner's arm motion."""
        self._upper_relative_to_plan = relative_to_plan
        self._upper_targets_dds = np.asarray(targets_dds_14, dtype=np.float32).flatten()[:14]
        self._upper_vel_dds = (
            None
            if velocities_dds_14 is None
            else np.asarray(velocities_dds_14, dtype=np.float32).flatten()[:14]
        )

    def set_upper_body_wire17(
        self,
        positions_17: NDArray[Any] | None,
        velocities_17: NDArray[Any] | None,
        *,
        standing_base: bool = False,
    ) -> None:
        """Upper-body targets in SONIC wire order (17: waist + arms). None clears."""
        self._ub17_pos = (
            None if positions_17 is None else np.asarray(positions_17, dtype=np.float32).reshape(17)
        )
        self._ub17_vel = (
            None
            if velocities_17 is None
            else np.asarray(velocities_17, dtype=np.float32).reshape(17)
        )
        prev_standing_base = self._ub17_standing_base
        self._ub17_standing_base = bool(standing_base) if self._ub17_pos is not None else False
        if self._ub17_standing_base and not prev_standing_base:
            # Clean flush when returning from planner locomotion to Mode-0 standing manipulation
            self._needs_replan = False
            self._velocity_replan_pending = False
            self._trajectory = None
            self._desired_heading = None
            self._replan_timer = 0.0

    @property
    def has_upper_body_wire17(self) -> bool:
        """True when a manipulation skill currently owns 17-DoF upper-body wire17 targets."""
        return self._ub17_pos is not None

    def set_vr_3point(
        self, positions_9: NDArray[Any], orientations_12: NDArray[Any], t_now: float | None = None
    ) -> None:
        """VR 3-point teleop targets (encoder mode 1).

        Frame convention (matches C++ GatherVR3Point buffered path - values are
        copied into the encoder obs verbatim): point order left wrist, right
        wrist, head; positions root-relative (p_world - root_pos rotated into
        the root frame); orientations quat wxyz, root-relative
        (quat_mul(quat_inv(root_quat), q_world)); wrist offsets
        [0.18, -/+0.025, 0] and head offset [0, 0, 0.35] already applied by
        the sender. While fresh (< VR_STALE_SEC) the encoder runs in teleop
        mode; stale data reverts to planner obs.
        """
        self._vr_pos = np.asarray(positions_9, dtype=np.float32).reshape(9)
        self._vr_orn = np.asarray(orientations_12, dtype=np.float32).reshape(12)
        self._vr_time = time.perf_counter() if t_now is None else t_now

    def clear_vr_3point(self) -> None:
        self._vr_pos = None
        self._vr_orn = None
        self._vr_time = 0.0

    def _vr_active(self) -> bool:
        return self._vr_pos is not None and (time.perf_counter() - self._vr_time) < VR_STALE_SEC

    def _discard_in_flight_planner(self) -> None:
        if (
            self._planner_future is not None
            and not self._planner_future.cancel()
            and not self._planner_future.done()
        ):
            # ONNX cannot cancel a running call. Keep its original deadline and
            # wait for it before submitting fresh work, but discard its result.
            self._discard_planner_result = True
        else:
            self._planner_future = None
            self._planner_started_at = None
            self._discard_planner_result = False

    def set_source_stream(self, use_stream: bool) -> None:
        """Command-topic planner-flag inverse: True -> pose-topic motion."""
        use_stream = bool(use_stream)
        self._transition_from = None
        self._planner_return_seconds = None
        if use_stream != self._use_stream:
            self._discard_in_flight_planner()
            if not use_stream:
                self._trajectory = None
                self._traj_frame = 0
                self._planner_generation_frame = None
            self._needs_replan = not use_stream
            # Motion-source switch = heading re-anchor (C++ sets
            # reinitialize_heading_ on every motion switch). Without this the
            # next source keeps the previous source's heading delta - after a
            # clip, planner trajectories would stay anchored to the clip's
            # mocap heading and the policy turns instead of tracking.
            self._reset_heading_alignment()
        self._use_stream = use_stream

    @property
    def reference_transition_active(self) -> bool:
        return self._transition_from is not None or self._planner_return_seconds is not None

    def begin_pose_transition(self, seconds: float) -> None:
        """Blend the encoder reference, leaving feedback and decoder history intact."""
        if not math.isfinite(seconds) or seconds <= 0:
            raise ValueError("transition duration must be finite and positive")
        if self._last_reference_token is None or self._streamed is None:
            raise RuntimeError("a running policy and complete pose window are required")
        self.set_source_stream(True)
        self._start_reference_transition(seconds)

    def return_to_planner(self, seconds: float) -> None:
        """Keep balancing on the last pose while a fresh zero-velocity plan is computed."""
        if not math.isfinite(seconds) or seconds <= 0:
            raise ValueError("transition duration must be finite and positive")
        if not self._use_stream or self._planner_return_seconds is not None:
            return
        self.set_velocity(0.0, 0.0, 0.0)
        self._planner_cmd = None
        self._mode_override = LOCOMOTION_MODES["SLOW_WALK"]
        self._mode_queue.clear()
        self._trajectory = None
        self._traj_frame = 0
        self._planner_generation_frame = None
        self._discard_in_flight_planner()
        self._planner_return_seconds = seconds
        self._transition_from = None
        self._needs_replan = True

    def _start_reference_transition(self, seconds: float) -> None:
        assert self._last_reference_token is not None
        self._transition_from = self._last_reference_token.copy()
        self._transition_tick = 0
        self._transition_ticks = max(1, math.ceil(seconds / POLICY_DT))

    def _blend_reference(self, token: NDArray[Any]) -> NDArray[Any]:
        if self._transition_from is not None:
            self._transition_tick += 1
            phase = min(1.0, self._transition_tick / self._transition_ticks)
            weight = phase * phase * (3.0 - 2.0 * phase)
            token = (1.0 - weight) * self._transition_from + weight * token
            if phase >= 1.0:
                self._transition_from = None
        self._last_reference_token = token.copy()
        return token

    def _reset_heading_alignment(self) -> None:
        self._heading_delta_quat = np.array([1, 0, 0, 0], dtype=np.float64)
        self._heading_initialized = False
        self._desired_heading = None
        self._was_turning = False

    def apply_heading_increment(self, increment_rad: float) -> None:
        """Operator yaw adjustment (pose-topic heading_increment field, pico
        joystick). C++ accumulates it into HeadingState.delta_heading, applied
        left of the ref-alignment quat; folding it into _heading_delta_quat is
        equivalent and resets with it on re-anchor."""
        if increment_rad == 0.0:
            return
        half = 0.5 * float(increment_rad)
        yaw_quat = np.array([math.cos(half), 0.0, 0.0, math.sin(half)], dtype=np.float64)
        self._heading_delta_quat = _quat_multiply(yaw_quat, self._heading_delta_quat)

    def set_planner_command(
        self,
        mode: int,
        movement: NDArray[Any],
        facing: NDArray[Any],
        speed: float = -1.0,
        height: float = -1.0,
    ) -> None:
        """Direct planner command (C++ planner-topic semantics); overrides twist mapping."""
        self._planner_cmd = {
            "mode": int(mode),
            "movement": np.asarray(movement, dtype=np.float32).reshape(3),
            "facing": np.asarray(facing, dtype=np.float32).reshape(3),
            "speed": float(speed),
            "height": float(height),
        }
        self._needs_replan = True

    def clear_planner_command(self) -> None:
        self._planner_cmd = None

    def play_clip(self, motion: StreamedMotion) -> None:
        """Play a disk reference clip through the streamed-motion path.

        Resets heading alignment so the clip is re-anchored to the robot's
        current heading (mirrors the C++ reference-motion switch)."""
        self._transition_from = None
        self._planner_return_seconds = None
        self._discard_in_flight_planner()
        self._streamed = motion
        self._streamed_frame = 0
        self._use_stream = True
        self._reset_heading_alignment()

    def stop_clip(self) -> None:
        """Back to planner-driven locomotion (heading re-anchors on the next
        planner trajectory - see set_source_stream)."""
        self._transition_from = None
        self._planner_return_seconds = None
        self._discard_in_flight_planner()
        self._use_stream = False
        self._streamed = None
        self._streamed_frame = 0
        self._merger.reset()
        self._trajectory = None
        self._traj_frame = 0
        self._planner_generation_frame = None
        self._needs_replan = True
        self._reset_heading_alignment()

    def apply_pose_message(self, fields: dict[str, NDArray[Any]]) -> dict[str, Any]:
        """Merge one decoded pose-topic chunk; returns a merge summary."""
        res = self._merger.merge(fields, self._streamed_frame)
        if res.error:
            logger.warning("SonicPipeline pose merge rejected", error=res.error)
            return {"error": res.error}
        self._streamed = res.motion
        if res.did_catchup_reset:
            self._streamed_frame = 0
        else:
            self._streamed_frame = max(0, self._streamed_frame - res.frame_offset_adjustment)
        return {
            "frames": res.motion.timesteps if res.motion else 0,
            "encode_mode": res.motion.encode_mode if res.motion else -1,
            "catchup": res.did_catchup_reset,
        }

    def set_pose_window(self, fields: dict[str, NDArray[Any]]) -> dict[str, Any]:
        """Replace the live pose reference with one complete rolling window."""
        self._merger.reset()
        return self.apply_pose_message(fields)

    def close(self) -> None:
        """Stop the background planner; reset() prepares a subsequent start."""
        self._planner_executor.shutdown(wait=True, cancel_futures=True)
        self._planner_closed = True

    def reset(self) -> None:
        self._last_reference_token = None
        self._transition_from = None
        self._planner_return_seconds = None
        if self._planner_closed:
            self._planner_executor = ThreadPoolExecutor(
                max_workers=1, thread_name_prefix="sonic-planner"
            )
            self._planner_closed = False
        self._his_ang_vel[:] = 0.0
        self._his_joint_pos[:] = 0.0
        self._his_joint_vel[:] = 0.0
        self._his_action[:] = 0.0
        self._his_gravity[:] = 0.0
        self._history_ptr = 0
        self._last_action[:] = 0.0
        self._obs_buffer[:] = 0.0
        self._trajectory = None
        self._traj_frame = 0
        self._replan_timer = 0.0
        self._step_count = 0
        self._needs_replan = True
        self._velocity_replan_pending = False
        self._reset_heading_alignment()
        self._vx = self._vy = self._yaw_rate = 0.0
        self._height_cmd = -1.0
        self._last_planned_velocity = (0.0, 0.0, 0.0)
        self._discard_in_flight_planner()
        self._upper_targets_dds = DEFAULT_ANGLES_DDS[15:].copy()
        self._upper_relative_to_plan = False
        self._planner_generation_frame = None
        self._mode_override = LOCOMOTION_MODES["SLOW_WALK"]
        self._mode_queue = []
        self._mode_dwell = 0.0
        self._merger.reset()
        self._streamed = None
        self._streamed_frame = 0
        self._use_stream = False
        self._planner_cmd = None
        self._upper_vel_dds = None
        self._ub17_pos = None
        self._ub17_vel = None
        self.clear_vr_3point()

    # -- encoder ----------------------------------------------------------

    def _build_standing_token(self) -> NDArray[Any]:
        enc_obs = np.zeros(ENCODER_OBS_DIM, dtype=np.float32)
        for i in range(ENCODER_REFERENCE_FRAMES):
            enc_obs[4 + i * NUM_JOINTS : 4 + (i + 1) * NUM_JOINTS] = DEFAULT_ANGLES_ONNX
            enc_obs[ANCHOR_HIST_OFFSET + i * 6 : ANCHOR_HIST_OFFSET + (i + 1) * 6] = _IDENTITY_6D
        out = self._encoder.run(None, {self._encoder_input: enc_obs.reshape(1, -1)})
        return out[0].squeeze().astype(np.float32)

    def _has_upper_body_targets(self) -> bool:
        if self._ub17_pos is not None or self._upper_relative_to_plan:
            return True
        return not np.allclose(self._upper_targets_dds, DEFAULT_ANGLES_DDS[15:], atol=1e-6)

    def _upper_body_17_onnx(self) -> NDArray[Any]:
        if self._ub17_pos is not None:
            return self._ub17_pos
        full = DEFAULT_ANGLES_ONNX.copy()
        for dds_i in range(15, 29):
            full[DDS_TO_ONNX[dds_i]] = self._upper_targets_dds[dds_i - 15]
        return full[UPPER_BODY_ONNX_INDICES]

    def _upper_body_vel_17_onnx(self) -> NDArray[Any]:
        if self._ub17_vel is not None:
            return self._ub17_vel
        full = np.zeros(NUM_JOINTS, dtype=np.float32)
        if self._upper_vel_dds is not None:
            for dds_i in range(15, 29):
                full[DDS_TO_ONNX[dds_i]] = self._upper_vel_dds[dds_i - 15]
        return full[UPPER_BODY_ONNX_INDICES]

    def _inject_upper_body(self, enc_obs: NDArray[Any]) -> None:
        """Encoder-observation injection (D3): replace positions and velocities
        across all 10 future reference frames.

        Full 17-joint wire targets (waist + arms, used by manipulation skills)
        replace all 17 upper-body joints. Arm-only targets leave the waist
        untouched. Relative targets translate the planned arm trajectories
        while preserving their swing and velocities.
        """
        if self._ub17_pos is not None:
            upper_vals = self._ub17_pos
            upper_vels = (
                self._ub17_vel
                if self._ub17_vel is not None
                else np.zeros(len(UPPER_BODY_ONNX_INDICES), dtype=np.float32)
            )
            indices = UPPER_BODY_ONNX_INDICES
        elif self._upper_relative_to_plan:
            positions = enc_obs[4:294].reshape(ENCODER_REFERENCE_FRAMES, NUM_JOINTS)
            positions[:, ARM_ONNX_INDICES] += self._upper_targets_dds
            if self._upper_vel_dds is not None:
                velocities = enc_obs[294:584].reshape(ENCODER_REFERENCE_FRAMES, NUM_JOINTS)
                velocities[:, ARM_ONNX_INDICES] += self._upper_vel_dds
            return
        else:
            upper_vals = self._upper_targets_dds
            upper_vels = (
                self._upper_vel_dds
                if self._upper_vel_dds is not None
                else np.zeros(len(ARM_ONNX_INDICES), dtype=np.float32)
            )
            indices = ARM_ONNX_INDICES
        for i in range(ENCODER_REFERENCE_FRAMES):
            pos = 4 + i * NUM_JOINTS
            vel = 294 + i * NUM_JOINTS
            for k, idx in enumerate(indices):
                enc_obs[pos + idx] = upper_vals[k]
                enc_obs[vel + idx] = upper_vels[k]

    def _build_encoder_obs(self, base_quat: NDArray[Any]) -> NDArray[Any]:
        enc_obs = np.zeros(ENCODER_OBS_DIM, dtype=np.float32)
        traj = self._trajectory
        assert traj is not None
        f_curr = min(self._traj_frame, traj.num_frames - 1)

        for i in range(ENCODER_REFERENCE_FRAMES):
            f = min(f_curr + i * ENCODER_FRAME_STRIDE, traj.num_frames - 1)
            enc_obs[4 + i * NUM_JOINTS : 4 + (i + 1) * NUM_JOINTS] = traj.joint_pos[f]
            enc_obs[294 + i * NUM_JOINTS : 294 + (i + 1) * NUM_JOINTS] = traj.joint_vel[f]

        if self._has_upper_body_targets():
            self._inject_upper_body(enc_obs)

        # SONIC v1.1 uses heading-normalized anchors.
        q_left_inv = _calc_heading_quat_inv(base_quat)
        for i in range(ENCODER_REFERENCE_FRAMES):
            f = min(f_curr + i * ENCODER_FRAME_STRIDE, traj.num_frames - 1)
            q_aligned = _quat_multiply(
                self._heading_delta_quat, traj.root_quat[f].astype(np.float64)
            )
            q_rel = _quat_multiply(q_left_inv, q_aligned)
            enc_obs[ANCHOR_HIST_OFFSET + i * 6 : ANCHOR_HIST_OFFSET + (i + 1) * 6] = _rotmat_to_6d(
                _quat_to_rotmat(q_rel)
            )
        return enc_obs

    def _build_teleop_encoder_obs(self, base_quat: NDArray[Any]) -> NDArray[Any]:
        """Encoder obs for teleop mode (1): mode scalar, lowerbody joint
        pos/vel history from the planner trajectory, single-frame anchor
        orientation, VR 3-point blocks. All other fields stay zero - the C++
        gathers ONLY the active mode's required observations into a zeroed
        buffer (GatherEncoderObservations)."""
        enc_obs = np.zeros(ENCODER_OBS_DIM, dtype=np.float32)
        enc_obs[0] = 1.0  # encoder_mode_4: scalar mode id, rest zeros
        traj = self._trajectory
        assert traj is not None
        f_curr = min(self._traj_frame, traj.num_frames - 1)

        for i in range(ENCODER_REFERENCE_FRAMES):
            f = min(f_curr + i * ENCODER_FRAME_STRIDE, traj.num_frames - 1)
            enc_obs[LOWERBODY_POS_OFFSET + i * 12 : LOWERBODY_POS_OFFSET + (i + 1) * 12] = (
                traj.joint_pos[f][LOWER_BODY_MJC_IN_ONNX]
            )
            enc_obs[LOWERBODY_VEL_OFFSET + i * 12 : LOWERBODY_VEL_OFFSET + (i + 1) * 12] = (
                traj.joint_vel[f][LOWER_BODY_MJC_IN_ONNX]
            )

        q_left_inv = _calc_heading_quat_inv(base_quat)
        q_aligned = _quat_multiply(
            self._heading_delta_quat, traj.root_quat[f_curr].astype(np.float64)
        )
        q_rel = _quat_multiply(q_left_inv, q_aligned)
        enc_obs[ANCHOR_SINGLE_OFFSET : ANCHOR_SINGLE_OFFSET + 6] = _rotmat_to_6d(
            _quat_to_rotmat(q_rel)
        )

        enc_obs[VR_POS_OFFSET : VR_POS_OFFSET + 9] = self._vr_pos
        enc_obs[VR_ORN_OFFSET : VR_ORN_OFFSET + 12] = self._vr_orn
        return enc_obs

    # -- planner ----------------------------------------------------------

    def _locomotion_mode(self, speed: float) -> int:
        # Centering the stick stops walking without forgetting the selected gait.
        if self._mode_override in (1, 2, 3) and speed < 0.05:
            return 0
        return self._mode_override

    def _velocity_replan_cooldown(self) -> float:
        """Minimum spacing between non-urgent analog-stick velocity replans."""
        if not self._planner_durations_ms:
            return 0.0
        recent_ms = float(np.median(list(self._planner_durations_ms)[-8:]))
        if recent_ms < SLOW_PLANNER_THRESHOLD_MS:
            return 0.0
        return min(
            MAX_VELOCITY_REPLAN_COOLDOWN_S,
            max(BLEND_FRAMES * POLICY_DT, 1.5 * recent_ms / 1000.0),
        )

    def _planner_look_ahead_frames(self) -> int:
        """Choose context look-ahead frames to match recent async planner latency.

        Fast TensorRT/desktop/mocked planners stay at LOOK_AHEAD_FRAMES (2 ticks =
        40 ms, matching C++ motion_look_ahead_steps). Slower Jetson ORT planners
        (~115-180 ms) look ahead 7-10 ticks so replans arrive at offset >= 0
        instead of discarding the first 4-8 context-aligned frames.
        """
        if not self._planner_durations_ms:
            return LOOK_AHEAD_FRAMES
        recent_ms = float(np.median(list(self._planner_durations_ms)[-8:]))
        needed = math.ceil(recent_ms / (POLICY_DT * 1000.0)) + 1
        return max(LOOK_AHEAD_FRAMES, min(MAX_LOOK_AHEAD_FRAMES, needed))

    def _build_planner_context(self, look_ahead_frames: int = LOOK_AHEAD_FRAMES) -> NDArray[Any]:
        context = np.zeros((4, 36), dtype=np.float32)
        if self._trajectory is not None and self._trajectory.num_frames > 4:
            traj = self._trajectory
            start = min(self._traj_frame + look_ahead_frames, traj.num_frames - 1)
            for n in range(4):
                f = min(start + n * (50.0 / 30.0), traj.num_frames - 1)
                f0, f1 = int(f), min(int(f) + 1, traj.num_frames - 1)
                alpha = f - f0
                context[n, 0:3] = (1 - alpha) * traj.root_pos[f0] + alpha * traj.root_pos[f1]
                context[n, 3:7] = _quat_lerp(traj.root_quat[f0], traj.root_quat[f1], alpha)
                context[n, 7:36] = ((1 - alpha) * traj.joint_pos[f0] + alpha * traj.joint_pos[f1])[
                    DDS_TO_ONNX
                ]
        else:
            root_pos = np.array([0.0, 0.0, DEFAULT_HEIGHT], dtype=np.float32)
            for n in range(4):
                context[n, 0:3] = root_pos
                context[n, 3:7] = self._cur_quat
                context[n, 7:36] = self._cur_q_dds
        return context

    def _build_planner_inputs(
        self, look_ahead_frames: int = LOOK_AHEAD_FRAMES
    ) -> dict[str, NDArray[Any]]:
        if self._planner_cmd is not None:
            # Direct planner command: mode/movement/facing given directly
            c = self._planner_cmd
            return self._planner_inputs_dict(
                c["mode"],
                c["movement"],
                c["facing"],
                c["speed"],
                c["height"],
                look_ahead_frames=look_ahead_frames,
            )
        speed = math.hypot(self._vx, self._vy)
        yaw = (
            _yaw_from_quat(self._cur_quat)
            if self._planner_return_seconds is not None
            else self._desired_heading
        )
        if yaw is None:
            yaw = _yaw_from_quat(self._cur_quat)
        if self._heading_initialized and self._planner_return_seconds is None:
            # The trajectory is in the planner's reference frame; the encoder
            # applies this alignment when tracking it in the robot's world frame.
            yaw -= _yaw_from_quat(self._heading_delta_quat)
        cos_h, sin_h = math.cos(yaw), math.sin(yaw)
        world_vx = self._vx * cos_h - self._vy * sin_h
        world_vy = self._vx * sin_h + self._vy * cos_h

        mode = self._locomotion_mode(speed)

        if speed > 0.05 and mode not in STATIC_MODES:
            move_dir = np.array([world_vx / speed, world_vy / speed, 0.0], dtype=np.float32)
        else:
            move_dir = np.zeros(3, dtype=np.float32)

        face_dir = np.array([cos_h, sin_h, 0.0], dtype=np.float32)

        if mode == 1:
            min_vel = BACKWARD_SLOW_WALK_MIN_VEL if self._vx < -0.05 else 0.1
            target_vel = max(min_vel, min(speed, 0.6))
        elif mode == 3:
            target_vel = max(1.5, min(speed, 3.0))
        else:
            target_vel = -1.0

        # Per-mode planner params (C++ applySpeedAndHeight): selected modes get
        # their canonical speed/height; an explicit set_base_height wins.
        params = MODE_PLANNER_PARAMS.get(mode)
        height = self._height_cmd
        if params is not None:
            mode_speed, mode_height = params
            if mode_speed > 0 and mode not in (1, 3):
                target_vel = mode_speed
            if mode_height > 0 and height < 0:
                height = mode_height

        # Native gamepad semantics: kneeling is stationary; centered sticks
        # stop crawling while retaining its posture and height.
        if mode in STATIC_FLOOR_MODES or (mode in CRAWLING_MODES and speed <= 0.05):
            target_vel = 0.0

        return self._planner_inputs_dict(
            mode, move_dir, face_dir, target_vel, height, look_ahead_frames=look_ahead_frames
        )

    def _planner_inputs_dict(
        self,
        mode: int,
        move_dir: NDArray[Any],
        face_dir: NDArray[Any],
        target_vel: float,
        height: float,
        *,
        look_ahead_frames: int = LOOK_AHEAD_FRAMES,
    ) -> dict[str, NDArray[Any]]:
        return planner_inputs(
            self._build_planner_context(look_ahead_frames=look_ahead_frames),
            mode,
            move_dir,
            face_dir,
            target_vel,
            height,
        )

    def _warm_planner(self) -> None:
        logger.info("SonicPipeline warming planner")
        started = time.perf_counter()
        inputs = self._build_planner_inputs()
        # A first successful call does not exercise ORT's cached allocations.
        for _ in range(2):
            self._validate_planner_result(self._planner.run(None, inputs))
        self._planner_cold_start_ms = (time.perf_counter() - started) * 1000.0
        logger.info(
            "SonicPipeline planner warm",
            cold_start_ms=round(self._planner_cold_start_ms, 3),
        )

    def _submit_planner(self) -> bool:
        if self._planner_future is not None and not self._planner_future.done():
            return False
        look_ahead = self._planner_look_ahead_frames()
        inputs = self._build_planner_inputs(look_ahead_frames=look_ahead)
        self._planner_generation_frame = (
            min(self._traj_frame + look_ahead, self._trajectory.num_frames - 1)
            if self._trajectory is not None and self._trajectory.num_frames > 4
            else None
        )
        self._planner_started_at = time.perf_counter()
        self._planner_future = self._planner_executor.submit(self._planner.run, None, inputs)
        self._last_planned_velocity = (self._vx, self._vy, self._yaw_rate)
        return True

    def wait_for_planner(self) -> None:
        """Finish a pending inference before advancing a stepped simulation.

        The next step consumes it through the ordinary asynchronous result path.
        Live control never waits on the planner.
        """
        if self._planner_future is not None:
            wait((self._planner_future,))

    def _check_planner_result(self) -> None:
        if self._planner_future is None:
            return
        if self._planner_future.done():
            future = self._planner_future
            started_at = self._planner_started_at
            discard = self._discard_planner_result
            self._planner_future = None
            self._planner_started_at = None
            self._discard_planner_result = False
            if discard:
                return
            try:
                self._apply_planner_result(future.result())
            except Exception as exc:
                raise G1ControlError("planner inference failed") from exc
            if started_at is not None:
                self._planner_durations_ms.append((time.perf_counter() - started_at) * 1000.0)
            return
        if self._planner_started_at is not None and (
            time.perf_counter() - self._planner_started_at >= PLANNER_TIMEOUT_SECONDS
        ):
            raise G1ControlError("planner inference timeout")

    def _validate_planner_result(self, result: list[Any]) -> tuple[NDArray[Any], int]:
        try:
            return validate_planner_result(result)
        except G1ControlError as exc:
            logger.warning("SONIC planner output rejected", reason=str(exc), step=self._step_count)
            raise

    def _apply_planner_result(self, result: list[Any]) -> None:
        qpos_30hz, num_frames = self._validate_planner_result(result)
        new_traj = self._resample_to_50hz(qpos_30hz, num_frames)

        if (
            self._trajectory is not None
            and self._trajectory.num_frames > 0
            and self._planner_generation_frame is not None
        ):
            old, old_f = self._trajectory, self._traj_frame
            # Context starts at the generation frame. Align the returned motion
            # to playback now, including frames advanced during async inference.
            offset = self._planner_generation_frame - old_f
            length = offset + new_traj.num_frames
            if length <= 0:
                self._needs_replan = True
                return
            merged = _Trajectory(length)
            blend_start = max(0, offset)
            for f in range(length):
                of = min(old_f + f, old.num_frames - 1)
                nf = max(0, min(f - offset, new_traj.num_frames - 1))
                w_new = max(0.0, min(1.0, (f - blend_start) / BLEND_FRAMES))
                w_old = 1.0 - w_new
                merged.joint_pos[f] = w_old * old.joint_pos[of] + w_new * new_traj.joint_pos[nf]
                merged.joint_vel[f] = w_old * old.joint_vel[of] + w_new * new_traj.joint_vel[nf]
                merged.root_pos[f] = w_old * old.root_pos[of] + w_new * new_traj.root_pos[nf]
                merged.root_quat[f] = _quat_lerp(old.root_quat[of], new_traj.root_quat[nf], w_new)
            merged.num_frames = length
            new_traj = merged

        if self._planner_return_seconds is not None:
            seconds = self._planner_return_seconds
            self.set_source_stream(False)
            self._streamed = None
            self._merger.reset()
            self._needs_replan = False
            self._start_reference_transition(seconds)
        self._trajectory = new_traj
        self._traj_frame = 0
        self._anchor_planner_heading()

    def _anchor_planner_heading(self) -> None:
        if self._trajectory is None or self._trajectory.num_frames <= 0:
            return
        init_heading = heading_quat(self._cur_quat)
        init_ref_inv = _calc_heading_quat_inv(self._trajectory.root_quat[0])
        if not self._heading_initialized:
            self._heading_delta_quat = _quat_multiply(init_heading, init_ref_inv)
            self._heading_initialized = True
            return
        # If gantry/slip caused open-loop planner root yaw to drift far from real pelvis yaw,
        # re-sync _heading_delta_quat so the encoder never tracks a 90-180 deg phantom twist.
        aligned = _quat_multiply(
            self._heading_delta_quat, self._trajectory.root_quat[0].astype(np.float64)
        )
        drift = _yaw_from_quat(aligned) - _yaw_from_quat(self._cur_quat)
        drift = math.atan2(math.sin(drift), math.cos(drift))
        if abs(drift) > HEADING_DRIFT_REANCHOR_RAD:
            self._heading_delta_quat = _quat_multiply(init_heading, init_ref_inv)

    def _resample_to_50hz(self, qpos_30hz: NDArray[Any], n30: int) -> _Trajectory:
        qpos = resample_qpos(qpos_30hz, n30)
        n50 = len(qpos)
        traj = _Trajectory(n50)
        traj.root_pos[:] = qpos[:, :3]
        traj.root_quat[:] = qpos[:, 3:7]
        traj.joint_pos[:] = qpos[:, 7:][:, ONNX_TO_DDS]
        for f in range(n50 - 1):
            traj.joint_vel[f] = (traj.joint_pos[f + 1] - traj.joint_pos[f]) * 50.0
        if n50 > 1:
            traj.joint_vel[-1] = traj.joint_vel[-2]
        traj.num_frames = n50
        return traj

    # -- step -------------------------------------------------------------

    def _nan_check(self, name: str, arr: NDArray[Any]) -> bool:
        if np.isnan(arr).any() or np.isinf(arr).any():
            if self._nan_reported < 10:
                logger.warning(
                    "SonicPipeline non-finite tensor",
                    tensor=name,
                    step=self._step_count,
                    sample=np.asarray(arr).ravel()[:8].tolist(),
                )
                self._nan_reported += 1
            return True
        return False

    def step(
        self,
        q_dds: NDArray[Any],
        dq_dds: NDArray[Any],
        base_quat_wxyz: NDArray[Any],
        gyro_body: NDArray[Any],
        gravity_body: NDArray[Any],
    ) -> NDArray[Any]:
        """One 50 Hz policy step. Returns 29 position targets, DDS order."""
        self._step_count += 1

        # Invalid observations must reach the task's latched damping response.
        bad = (
            self._nan_check("q_dds", np.asarray(q_dds))
            or self._nan_check("dq_dds", np.asarray(dq_dds))
            or self._nan_check("base_quat", np.asarray(base_quat_wxyz))
            or self._nan_check("gyro", np.asarray(gyro_body))
            or self._nan_check("gravity", np.asarray(gravity_body))
        )
        qn = float(np.linalg.norm(np.asarray(base_quat_wxyz, dtype=np.float64)))
        if qn < 0.5:
            if self._nan_reported < 10:
                logger.warning(
                    "SonicPipeline degenerate base quaternion",
                    norm=qn,
                    step=self._step_count,
                )
                self._nan_reported += 1
            bad = True
        if bad:
            raise G1ControlError("invalid robot policy input")
        self._cur_quat = np.asarray(base_quat_wxyz, dtype=np.float64)
        self._cur_q_dds = np.asarray(q_dds, dtype=np.float32)

        self._check_planner_result()

        if not self._use_stream and self._planner_cmd is None:
            cur_yaw = _yaw_from_quat(self._cur_quat)
            if self._desired_heading is None:
                self._desired_heading = cur_yaw
            # Integrate once per policy step, bounded around actual pelvis yaw so
            # sustained rotation can never wind past +/-pi and flip facing_direction.
            if self._yaw_rate != 0.0:
                self._was_turning = True
                self._desired_heading += self._yaw_rate * POLICY_DT
                lead = math.atan2(
                    math.sin(self._desired_heading - cur_yaw),
                    math.cos(self._desired_heading - cur_yaw),
                )
                if abs(lead) > MAX_HEADING_LEAD_RAD:
                    self._desired_heading = cur_yaw + math.copysign(MAX_HEADING_LEAD_RAD, lead)
            elif self._was_turning:
                self._was_turning = False
                if math.hypot(self._vx, self._vy) < 0.05:
                    lead = math.atan2(
                        math.sin(self._desired_heading - cur_yaw),
                        math.cos(self._desired_heading - cur_yaw),
                    )
                    if abs(lead) > HEADING_RELEASE_DEADBAND_RAD:
                        # Stop turning cleanly at actual pelvis yaw rather than chasing
                        # leftover lead or walking off-axis along a stale heading.
                        self._desired_heading = cur_yaw
                        self._needs_replan = True

        # Staged floor transitions: hold each ladder rung for the dwell,
        # then advance (gamepad_manager.hpp transition timers).
        if self._mode_queue:
            self._mode_dwell += POLICY_DT
            if self._mode_dwell >= TRANSITION_DWELL_SEC:
                self._mode_override = self._mode_queue.pop(0)
                self._mode_dwell = 0.0
                self._needs_replan = True

        self._replan_timer += POLICY_DT
        speed = math.hypot(self._vx, self._vy)
        mode = self._locomotion_mode(speed)
        # A held yaw command needs fresh facing targets even without translation.
        moving = self._yaw_rate != 0.0 or (
            mode not in STATIC_MODES and (speed > 0.05 or mode not in CRAWLING_MODES)
        )
        if speed >= 1.2 or mode == 3:
            interval = REPLAN_INTERVAL_RUNNING
        elif mode == 8:  # CRAWLING replans faster (C++ 0.2 s)
            interval = REPLAN_INTERVAL_CRAWLING
        else:
            interval = REPLAN_INTERVAL_DEFAULT
        if self._yaw_rate != 0.0:
            interval = min(interval, REPLAN_INTERVAL_TURNING)
        traj_low = (
            self._trajectory is not None
            and self._traj_frame > self._trajectory.num_frames - 20
            and moving
        )
        velocity_replan_due = (
            self._velocity_replan_pending and self._replan_timer >= self._velocity_replan_cooldown()
        )
        standing_ub17 = self._ub17_pos is not None and self._ub17_standing_base and not moving
        if (
            not standing_ub17
            and (not self._use_stream or self._planner_return_seconds is not None)
            and (
                self._needs_replan
                or velocity_replan_due
                or (self._replan_timer >= interval and moving)
                or traj_low
            )
        ):
            # Preserve command changes, including a stop, while the worker is busy.
            if self._submit_planner():
                self._replan_timer = 0.0
                self._needs_replan = False
                self._velocity_replan_pending = False

        # Encoder token
        if self._use_stream and self._streamed is not None and self._streamed.timesteps > 0:
            if not self._heading_initialized:
                init_heading = heading_quat(self._cur_quat)
                init_ref_inv = _calc_heading_quat_inv(
                    self._streamed.root_quat[0].astype(np.float64)
                )
                self._heading_delta_quat = _quat_multiply(init_heading, init_ref_inv)
                self._heading_initialized = True
            token = self._run_encoder(self._build_streamed_encoder_obs(self._cur_quat))
        elif self._vr_active() and self._trajectory is not None and self._trajectory.num_frames > 0:
            token = self._run_encoder(self._build_teleop_encoder_obs(self._cur_quat))
        elif standing_ub17:
            enc_obs = np.zeros(ENCODER_OBS_DIM, dtype=np.float32)
            for i in range(ENCODER_REFERENCE_FRAMES):
                enc_obs[4 + i * NUM_JOINTS : 4 + (i + 1) * NUM_JOINTS] = DEFAULT_ANGLES_ONNX
                enc_obs[ANCHOR_HIST_OFFSET + i * 6 : ANCHOR_HIST_OFFSET + (i + 1) * 6] = (
                    _IDENTITY_6D
                )
            self._inject_upper_body(enc_obs)
            token = self._run_encoder(enc_obs)
        elif self._trajectory is not None and self._trajectory.num_frames > 0:
            token = self._run_encoder(self._build_encoder_obs(self._cur_quat))
        elif self._has_upper_body_targets():
            enc_obs = np.zeros(ENCODER_OBS_DIM, dtype=np.float32)
            for i in range(ENCODER_REFERENCE_FRAMES):
                enc_obs[4 + i * NUM_JOINTS : 4 + (i + 1) * NUM_JOINTS] = DEFAULT_ANGLES_ONNX
                enc_obs[ANCHOR_HIST_OFFSET + i * 6 : ANCHOR_HIST_OFFSET + (i + 1) * 6] = (
                    _IDENTITY_6D
                )
            self._inject_upper_body(enc_obs)
            token = self._run_encoder(enc_obs)
        else:
            token = self._standing_token

        token = self._blend_reference(token)

        # Proprio history (ONNX order)
        q_onnx = self._cur_q_dds[ONNX_TO_DDS]
        dq_onnx = np.asarray(dq_dds, dtype=np.float32)[ONNX_TO_DDS]
        ptr = self._history_ptr
        self._his_ang_vel[ptr] = np.asarray(gyro_body, dtype=np.float32)
        self._his_joint_pos[ptr] = q_onnx - DEFAULT_ANGLES_ONNX
        self._his_joint_vel[ptr] = dq_onnx
        self._his_action[ptr] = self._last_action
        # A zero vector is never a measured direction of gravity. Seed the
        # decoder's lookback with the first IMU sample on each activation.
        if self._step_count == 1:
            self._his_gravity[:] = gravity_body
        self._his_gravity[ptr] = np.asarray(gravity_body, dtype=np.float32)
        self._history_ptr = (ptr + 1) % HISTORY_LEN

        obs = self._obs_buffer
        obs[0:ENCODER_TOKEN_DIM] = token
        order = np.array(
            [(self._history_ptr + j) % HISTORY_LEN for j in range(HISTORY_LEN)],
            dtype=np.intp,
        )
        obs[64:94] = self._his_ang_vel[order].ravel()
        obs[94:384] = self._his_joint_pos[order].ravel()
        obs[384:674] = self._his_joint_vel[order].ravel()
        obs[674:964] = self._his_action[order].ravel()
        obs[964:994] = self._his_gravity[order].ravel()

        if self._nan_check("token", token) or self._nan_check("decoder_obs", obs):
            raise G1ControlError("non-finite decoder observation")
        decoder_started = time.perf_counter()
        out = self._decoder.run(None, {self._decoder_input: obs.reshape(1, -1)})
        self._decoder_durations_ms.append((time.perf_counter() - decoder_started) * 1000.0)
        actions = out[0].squeeze()[:NUM_JOINTS].astype(np.float32)
        if self._nan_check("actions", actions):
            raise G1ControlError("non-finite decoder output")
        self._last_action = actions.copy()

        # All 29 decoder actions applied directly - no post-decoder override
        # (D3; matches C++ CreatePolicyCommand).
        targets_onnx = DEFAULT_ANGLES_ONNX + actions * ACTION_SCALE_ONNX
        self._last_targets_dds = targets_onnx[DDS_TO_ONNX].copy()

        if self._use_stream and self._streamed is not None:
            self._streamed_frame = min(self._streamed_frame + 1, self._streamed.timesteps - 1)
        elif self._trajectory is not None:
            self._traj_frame = min(self._traj_frame + 1, self._trajectory.num_frames - 1)

        return targets_onnx[DDS_TO_ONNX]

    def _build_streamed_encoder_obs(self, base_quat: NDArray[Any]) -> NDArray[Any]:
        """Encoder obs from the streamed motion (pose topic).

        Mode 0 (protocol v1): joint fields step5, like a planner trajectory.
        Mode 2 (v2/v3): SMPL fields step1 + wrist positions step1, matching
        the C++ observation registry offsets.
        """
        motion = self._streamed
        assert motion is not None
        enc_obs = np.zeros(ENCODER_OBS_DIM, dtype=np.float32)
        enc_obs[0] = float(motion.encode_mode)
        f_curr = min(self._streamed_frame, motion.timesteps - 1)
        q_left_inv = _calc_heading_quat_inv(base_quat)

        if motion.encode_mode == 0:
            for i in range(ENCODER_REFERENCE_FRAMES):
                f = min(f_curr + i * ENCODER_FRAME_STRIDE, motion.timesteps - 1)
                enc_obs[4 + i * NUM_JOINTS : 4 + (i + 1) * NUM_JOINTS] = motion.joint_pos[f]
                enc_obs[294 + i * NUM_JOINTS : 294 + (i + 1) * NUM_JOINTS] = motion.joint_vel[f]
                q_aligned = _quat_multiply(
                    self._heading_delta_quat, motion.root_quat[f].astype(np.float64)
                )
                q_rel = _quat_multiply(q_left_inv, q_aligned)
                enc_obs[ANCHOR_HIST_OFFSET + i * 6 : ANCHOR_HIST_OFFSET + (i + 1) * 6] = (
                    _rotmat_to_6d(_quat_to_rotmat(q_rel))
                )
            if self._has_upper_body_targets():
                self._inject_upper_body(enc_obs)
        else:
            assert motion.smpl_joints is not None
            for i in range(SMPL_REFERENCE_FRAMES):
                f = min(f_curr + i, motion.timesteps - 1)
                o = SMPL_JOINTS_OFFSET + i * 72
                enc_obs[o : o + 72] = motion.smpl_joints[f].ravel()
                q_aligned = _quat_multiply(
                    self._heading_delta_quat, motion.root_quat[f].astype(np.float64)
                )
                q_rel = _quat_multiply(q_left_inv, q_aligned)
                ao = SMPL_ANCHOR_OFFSET + i * 6
                enc_obs[ao : ao + 6] = _rotmat_to_6d(_quat_to_rotmat(q_rel))
                wo = WRISTS_OFFSET + i * 6
                enc_obs[wo : wo + 6] = motion.joint_pos[f][WRIST_ONNX_INDICES]
        return enc_obs

    def _run_encoder(self, enc_obs: NDArray[Any]) -> NDArray[Any]:
        if enc_obs.shape != (ENCODER_OBS_DIM,):
            raise ValueError(
                f"SONIC v1.1 encoder observation has shape "
                f"{enc_obs.shape}, expected ({ENCODER_OBS_DIM},)"
            )
        started = time.perf_counter()
        out = self._encoder.run(None, {self._encoder_input: enc_obs.reshape(1, -1)})
        self._encoder_durations_ms.append((time.perf_counter() - started) * 1000.0)
        return out[0].squeeze().astype(np.float32)

    # -- telemetry --------------------------------------------------------

    def snapshot(self) -> dict[str, Any]:
        speed = math.hypot(self._vx, self._vy)
        mode = self._locomotion_mode(speed)
        stream_backlog_frames = (
            max(self._streamed.timesteps - self._streamed_frame - 1, 0)
            if self._streamed is not None
            else 0
        )
        return {
            "sonic_pipeline": "sonic-v1.1",
            "encoder_obs_dim": ENCODER_OBS_DIM,
            "smpl_reference_frames": SMPL_REFERENCE_FRAMES,
            "mode": mode,
            "mode_override": self._mode_override,
            "mode_queue": list(self._mode_queue),
            "speed": speed,
            "desired_heading": self._desired_heading,
            "trajectory": self._trajectory is not None,
            "traj_frame": self._traj_frame,
            "traj_frames_total": (self._trajectory.num_frames if self._trajectory else 0),
            "action_norm": float(np.linalg.norm(self._last_action)),
            "upper_body_active": self._has_upper_body_targets(),
            "stream_active": self._use_stream,
            "stream_frames": self._streamed.timesteps if self._streamed else 0,
            "stream_frame": self._streamed_frame,
            "stream_backlog_frames": stream_backlog_frames,
            "stream_encode_mode": self._streamed.encode_mode if self._streamed else -1,
            "vr_active": self._vr_active(),
            "vr_age_sec": (
                round(time.perf_counter() - self._vr_time, 3) if self._vr_pos is not None else -1.0
            ),
            "encoder_timing_ms": _timing_summary(self._encoder_durations_ms),
            "decoder_timing_ms": _timing_summary(self._decoder_durations_ms),
            "planner_cold_start_ms": round(self._planner_cold_start_ms, 3),
            "planner_timing_ms": _timing_summary(self._planner_durations_ms),
        }


def _timing_summary(samples: deque[float]) -> dict[str, float | int]:
    if not samples:
        return {"samples": 0, "mean": 0.0, "p95": 0.0, "p99": 0.0, "max": 0.0}
    values = np.asarray(samples, dtype=np.float64)
    return {
        "samples": len(samples),
        "mean": round(float(np.mean(values)), 3),
        "p95": round(float(np.percentile(values, 95)), 3),
        "p99": round(float(np.percentile(values, 99)), 3),
        "max": round(float(np.max(values)), 3),
    }

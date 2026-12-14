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

"""Matched approach/lift replay with physical endpoints, not a grasp or teleop."""

import json

from dimos.evals.environments.g1_tracking import (
    TrackingArrival,
    TrackingEnvironment,
    grade_dense,
    sha256,
)
from dimos.evals.environments.lib.arrival import ArrivalLimits
from dimos.evals.types import EvalCase
from dimos.utils.data import get_data

_DATA = get_data("c16b0a70d6f24c9b01f1e9ba95b65754/g1_tote_walk_lift")
_PROTOCOL = _DATA / "protocol.json"
_MOTION = _DATA / "reference.npz"
_PROTOCOL_SHA256 = "80d928c6c5b5749af62c307836a5fed72a8913854f2c3d6662c6d00094657903"
_MOTION_SHA256 = "4b3005d153d7475efbd8ec1c8900cfd5e64214c77bb0b1b90c79335231edad00"
if sha256(_PROTOCOL) != _PROTOCOL_SHA256 or sha256(_MOTION) != _MOTION_SHA256:
    raise ValueError("Packaged tote replay reference/protocol checksum mismatch")
_protocol = json.loads(_PROTOCOL.read_text())
_arrival = TrackingArrival(
    body_names=("left_wrist_yaw_link", "right_wrist_yaw_link", "torso_link"),
    positions=tuple(tuple(row) for row in _protocol["goal"]["positions"]),
    orientations=tuple(tuple(row) for row in _protocol["goal"]["orientations"]),
    start_frame=_protocol["lift_start_frame"],
    reference_finished_frame=round(_protocol["lift_finished_time"] * 50),
    limits=ArrivalLimits(**_protocol["arrival_limits"]),
)

SUITE = [
    EvalCase(
        id=f"continuous_approach_lift_seed_{seed}",
        inputs="Replay the measured approach and planned whole-body lift. Require the fixed wrist/torso endpoints to settle; this is reference fidelity, not a grasp or operator workflow.",
        environment=TrackingEnvironment(
            seed=seed,
            frames=_protocol["frames"],
            initial_joint_noise_rad=_protocol["initial_joint_noise_rad"],
            motion=_MOTION,
            motion_sha256=_MOTION_SHA256,
            motion_provenance=_protocol,
            spawn_xy=tuple(_protocol["spawn_xy"]),
            heading_rad=_protocol["heading_rad"],
            gripper_opening=0.6,
            arrival=_arrival,
        ),
        grade=grade_dense,
        tags=frozenset({"g1", "fidelity", "tote_approach_lift", f"seed_{seed}"}),
        timeout_s=90.0,
    )
    for seed in _protocol["seeds"]
]

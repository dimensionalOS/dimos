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


def reference_cases(
    asset: str, protocol_hash: str, motion_hash: str, case_prefix: str, tag: str
) -> list[EvalCase]:
    data = get_data(asset)
    protocol_path, motion = data / "protocol.json", data / "reference.npz"
    if sha256(protocol_path) != protocol_hash or sha256(motion) != motion_hash:
        raise ValueError(f"Packaged {asset} reference/protocol checksum mismatch")
    protocol = json.loads(protocol_path.read_text())
    arrival = TrackingArrival(
        body_names=("left_wrist_yaw_link", "right_wrist_yaw_link", "torso_link"),
        positions=tuple(tuple(row) for row in protocol["goal"]["positions"]),
        orientations=tuple(tuple(row) for row in protocol["goal"]["orientations"]),
        start_frame=protocol["lift_start_frame"],
        reference_finished_frame=round(protocol["lift_finished_time"] * 50),
        limits=ArrivalLimits(**protocol["arrival_limits"]),
    )
    return [
        EvalCase(
            id=f"{case_prefix}_seed_{seed}",
            inputs="Replay the declared robot reference and require fixed wrist/torso endpoints to settle. This is reference fidelity, not a grasp or operator workflow.",
            environment=TrackingEnvironment(
                seed=seed,
                frames=protocol["frames"],
                initial_joint_noise_rad=protocol["initial_joint_noise_rad"],
                motion=motion,
                motion_sha256=motion_hash,
                motion_provenance=protocol,
                spawn_xy=tuple(protocol["spawn_xy"]),
                heading_rad=protocol["heading_rad"],
                gripper_opening=0.6,
                arrival=arrival,
            ),
            grade=grade_dense,
            tags=frozenset({"g1", "fidelity", tag, f"seed_{seed}", f"{tag}_seed_{seed}"}),
            timeout_s=90.0,
        )
        for seed in protocol["seeds"]
    ]


SUITE = reference_cases(
    "g1_tote_walk_lift",
    "80d928c6c5b5749af62c307836a5fed72a8913854f2c3d6662c6d00094657903",
    "4b3005d153d7475efbd8ec1c8900cfd5e64214c77bb0b1b90c79335231edad00",
    "continuous_approach_lift",
    "tote_approach_lift",
) + reference_cases(
    "g1_tote_pregrasp",
    "577c76820e370d37011fc215fde442c50b4376286eab31d44774b72501f9531d",
    "f67eda98e95d926f37033cac919d5059c9b0beec523ae2854977341c94cfa2e9",
    "raised_pregrasp",
    "tote_pregrasp",
)

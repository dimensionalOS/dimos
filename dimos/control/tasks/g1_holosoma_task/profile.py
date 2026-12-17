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

"""Root frames, estimator choice and tracker-specific inputs for Holosoma."""

from __future__ import annotations

from dimos.control.coordinator import TaskConfig
from dimos.robot.unitree.g1.commissioning import CommissioningMode
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES


def holosoma_task(
    *,
    policy: str,
    simulation: bool,
    commissioning: CommissioningMode | None,
    source: str,
    learned: bool,
    survey_frame: str,
    odom_frame: str,
    imu_frame: str,
    interactive_kitchen: bool,
) -> TaskConfig:
    local_lio = source == "pointlio" and not simulation
    alignment = {
        "pointlio": "odometry" if local_lio else "simulator_truth_once",
        "premap": "premap",
        "workspace": "survey",
        "packing": "survey",
        "truth": "simulator_truth",
    }
    frames = {"premap": "map", "workspace": survey_frame, "packing": "workspace"}
    if local_lio:
        frames[source] = "odom"
    return TaskConfig(
        name=policy,
        type="g1_holosoma",
        joint_names=list(G1_JOINT_NAMES),
        priority=50,
        auto_start=True,
        params={
            "simulation": simulation,
            "variant": policy.removeprefix("holosoma_"),
            "backend": "tensorrt" if local_lio else "cpu",
            "commissioning": commissioning,
            "root_timeout": 0.5 if local_lio else 0.075 if commissioning else 0.15,
            "learned_reference": learned,
            "auto_arm": simulation,
            "auto_dry_run": not simulation,
            "default_ramp_seconds": 0.0 if simulation else 3.0,
            "root_source": "pointlio"
            if source in ("pointlio", "premap")
            else "workspace"
            if source in ("workspace", "packing")
            else "simulator_truth",
            "root_alignment_source": alignment[source],
            "root_frame": frames.get(source, odom_frame),
            "pelvis_frame": imu_frame,
            "gripper_sources": ("left_dex1", "right_dex1"),
            "interactive_kitchen": interactive_kitchen,
        },
    )

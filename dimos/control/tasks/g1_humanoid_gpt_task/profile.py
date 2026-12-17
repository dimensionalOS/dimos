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

"""Provider and reference selection for the G1 Humanoid-GPT tracker."""

from __future__ import annotations

from dimos.control.coordinator import TaskConfig
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES


def humanoid_gpt_task(*, simulation: bool) -> TaskConfig:
    return TaskConfig(
        name="humanoid_gpt",
        type="g1_humanoid_gpt",
        joint_names=list(G1_JOINT_NAMES),
        priority=50,
        auto_start=True,
        params={
            "simulation": simulation,
            "provider": "CPUExecutionProvider" if simulation else "TensorrtExecutionProvider",
            "learned_reference": simulation,
            "auto_arm": simulation,
            "auto_dry_run": not simulation,
            "default_ramp_seconds": 0.0 if simulation else 3.0,
        },
    )


def humanoid_gpt_standby() -> TaskConfig:
    """Simulation-only standby for a stationary controller handover."""
    return TaskConfig(
        name="humanoid_gpt",
        type="g1_humanoid_gpt",
        joint_names=list(G1_JOINT_NAMES),
        priority=50,
        params={"simulation": True, "provider": "CPUExecutionProvider"},
    )

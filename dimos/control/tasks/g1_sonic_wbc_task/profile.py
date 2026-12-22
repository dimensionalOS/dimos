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

"""SONIC planner, operator inputs and Dex1 task selection for the G1."""

from __future__ import annotations

import platform

from dimos.control.coordinator import TaskConfig
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES


def sonic_task(*, simulation: bool, coordinated_hands: bool) -> TaskConfig:
    return TaskConfig(
        name="sonic",
        type="g1_sonic_wbc_dex1" if coordinated_hands else "g1_sonic_wbc",
        joint_names=list(G1_JOINT_NAMES),
        priority=50,
        auto_start=True,
        params={
            "simulation": simulation,
            "cpu_simulation": simulation and platform.system() == "Darwin",
            "tick_rate": 50.0,
            "auto_arm": simulation and not coordinated_hands,
            "auto_dry_run": not simulation,
            "default_ramp_seconds": 0.0 if simulation else 3.0,
            "webxr_enabled": True,
            "walk_arm_guard": not simulation,
        },
    )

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

"""Arm impedance settings shared by the R1 Pro simulation and hardware trials."""

from dimos.control.coordinator import TaskConfig
from dimos.robot.galaxea.r1pro.joylo import ARMS

# The arm spring for the r1pro-control driver, per joint J1 to J7, the same on both arms.
_DRIVER_SPRING = {
    "stiffness": (150.0, 150.0, 90.0, 150.0, 90.0, 90.0, 90.0),  # N·m/rad
    "damping": (16.0, 16.0, 4.0, 8.0, 3.0, 3.0, 3.0),  # N·m·s/rad
    "max_torque": (12.0, 12.0, 7.0, 7.0, 3.0, 3.0, 3.0),  # N·m
}
# The arm spring for the WIM node and the simulation, the same on every joint.
_WIM_SPRING = {"stiffness": 45.0, "damping": 6.0, "max_torque": 2.0}


def joylo_impedance_task(arm_rate: float, *, arm_driver: bool = False) -> TaskConfig:
    """JoyLo's arm follower: each arm joint is pulled toward its leader's angle by a spring.

    Args:
        arm_rate: Fastest each arm joint's target moves, in rad/s.
        arm_driver: Use the spring for the r1pro-control driver. Otherwise every joint
            gets 45 N·m/rad, 6 N·m·s/rad and at most 2 N·m from the spring.
    """
    if arm_driver:
        spring = {
            key: dict(zip(ARMS, per_joint * 2, strict=True))
            for key, per_joint in _DRIVER_SPRING.items()
        }
    else:
        spring = {key: dict.fromkeys(ARMS, value) for key, value in _WIM_SPRING.items()}
    return TaskConfig(
        name="leader_impedance",
        type="joint_impedance",
        joint_names=list(ARMS),
        priority=10,
        stream_bind={"joint_command": "leader_joint_command"},
        params={**spring, "velocity_limits": dict.fromkeys(ARMS, arm_rate)},
    )

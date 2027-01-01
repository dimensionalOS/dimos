# Copyright 2026-2027 Dimensional Inc.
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

"""The simulated xArm7 alone, control and sensors, for an agent or a policy that runs outside."""

from __future__ import annotations

from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.manipulators.xarm.blueprints.basic import xarm_coordinator, xarm_gripper_task
from dimos.robot.manipulators.xarm.blueprints.teleop import XArmJogCoordinator, xarm_jog_task
from dimos.robot.manipulators.xarm.config import (
    XARM7_SIM_PATH,
    make_xarm7_sim_module_kwargs,
    make_xarm7_sim_robot_config,
)
from dimos.robot.raw_robot_bridge import RawRobotBridge

# Robot-only stack: control and sensors, exposed as plain Zenoh topics for agents without dimOS.
xarm_sim = autoconnect(
    xarm_coordinator(
        "xarm7",
        cls=XArmJogCoordinator,
        tasks=[
            xarm_jog_task(
                make_xarm7_sim_robot_config(robot="arm"), "link_tcp", max_joint_velocity_rad_s=0.5
            ),
            xarm_gripper_task(),
        ],
        simulated=True,
        sim_module_kwargs={
            **make_xarm7_sim_module_kwargs(XARM7_SIM_PATH),
            "base_frame_id": "world",
        },
        publish_frame_poses=True,
    ),
    RawRobotBridge.blueprint(
        camera_frame="wrist_camera_color_optical_frame",
        ee_frame="link_tcp",
        gripper_joint="arm/drive_joint",
        # drive_joint is closed at 0.85 rad and open at 0.
        gripper_range=(0.85, 0.0),
    ),
)

xarm_sim_policy = autoconnect(
    xarm_coordinator(
        "xarm7",
        simulated=True,
        sim_module_kwargs={
            **make_xarm7_sim_module_kwargs(XARM7_SIM_PATH),
            "base_frame_id": "world",
        },
    ),
)

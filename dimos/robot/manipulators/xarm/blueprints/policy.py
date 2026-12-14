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

"""xArm7 stacks for a trained policy, in MuJoCo and on the real arm.

A policy drives arm and gripper through the coordinator's joint_trajectory task
(``arm/joint1`` .. ``arm/joint7`` and ``arm/drive_joint``, 0 open to 0.85 rad closed)
and sees one 640x480 ``color_image``: the MuJoCo wrist camera, or the RealSense on the
real wrist. Nothing else drives the arm. The eval adds the policy module.
"""

from __future__ import annotations

from dimos.core.coordination.blueprints import autoconnect
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.robot.manipulators.xarm.blueprints.basic import xarm_coordinator
from dimos.robot.manipulators.xarm.config import XARM7_SIM_PATH, make_xarm7_sim_module_kwargs

# The MuJoCo camera's size, so a policy sees the same picture size in sim and on hardware.
POLICY_IMAGE_WIDTH = 640
POLICY_IMAGE_HEIGHT = 480

xarm_sim_policy = autoconnect(
    xarm_coordinator(
        "xarm7",
        simulated=True,
        sim_module_kwargs={
            **make_xarm7_sim_module_kwargs(XARM7_SIM_PATH),
            "base_frame_id": "world",
        },
        publish_frame_poses=True,
    ),
)

# The arm's address is given at run time: XARMCONNECTION__IP=192.168.1.185.
xarm_policy = autoconnect(
    xarm_coordinator("xarm7"),
    RealSenseCamera.blueprint(width=POLICY_IMAGE_WIDTH, height=POLICY_IMAGE_HEIGHT),
)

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

"""xArm7 stacks for a trained policy, in MuJoCo and on the real arm."""

from __future__ import annotations

from dimos.core.coordination.blueprints import autoconnect
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.imitation.policy.lerobot.module import LeRobotPolicyModuleConfig
from dimos.robot.manipulators.xarm.blueprints.basic import xarm_coordinator
from dimos.robot.manipulators.xarm.config import XARM7_SIM_PATH, make_xarm7_sim_module_kwargs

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

xarm_policy = autoconnect(
    xarm_coordinator("xarm7"),
    # The policy module's default image size; change both with REALSENSECAMERA__WIDTH/HEIGHT
    # and the subject's image_width/image_height.
    RealSenseCamera.blueprint(
        width=LeRobotPolicyModuleConfig.model_fields["image_width"].default,
        height=LeRobotPolicyModuleConfig.model_fields["image_height"].default,
    ),
)

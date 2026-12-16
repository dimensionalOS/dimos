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
"""The robots eval contracts name."""

from __future__ import annotations

from dimos.evals.contract import Embodiment
from dimos.imitation.policy.lerobot.module import LeRobotPolicyModuleConfig
from dimos.robot.manipulators._modeling import joint_names

WRIST_CAMERA = "camera/wrist"

_POLICY_IMAGE = LeRobotPolicyModuleConfig.model_fields
XARM7 = Embodiment(
    name="xarm7",
    joint_names=(*joint_names(7, prefix="arm/joint"), "arm/drive_joint"),
    cameras={
        WRIST_CAMERA: (_POLICY_IMAGE["image_height"].default, _POLICY_IMAGE["image_width"].default)
    },
)

EMBODIMENTS = {embodiment.name: embodiment for embodiment in (XARM7,)}

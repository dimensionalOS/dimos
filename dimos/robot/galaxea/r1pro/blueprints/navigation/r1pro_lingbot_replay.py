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

"""The LingBot navigation pipeline driven by saved Sim2/R1 sensor frames."""

from dimos.core.coordination.blueprints import autoconnect
from dimos.perception.lingbot.module import LingBotDepth
from dimos.perception.lingbot.replay import LingBotReplay
from dimos.robot.galaxea.r1pro.blueprints.navigation.r1pro_lingbot_nav import (
    r1pro_lingbot_mapping,
)
from dimos.robot.galaxea.r1pro.config import R1PRO_CHASSIS_WIDTH_M, R1PRO_ROTATION_DIAMETER_M

r1pro_lingbot_replay = (
    autoconnect(
        LingBotReplay.blueprint(),
        r1pro_lingbot_mapping().remappings(
            [
                # Fixtures contain no robot body; live hardware uses URDF clearing here.
                (LingBotDepth, "depth_cloud", "body_cleared_cloud"),
            ]
        ),
    )
    .namespace("lingbot_replay", share_tf=False)
    .global_config(
        transport="zenoh",
        n_workers=7,
        robot_width=R1PRO_CHASSIS_WIDTH_M,
        robot_rotation_diameter=R1PRO_ROTATION_DIAMETER_M,
    )
)

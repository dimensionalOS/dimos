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

"""The real G1: its USD, Unitree's walking controller (or its joints, --choice Controller=joints) and its Mid-360."""

from pathlib import Path

from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.hardware.hardware_module import HardwareModule
from dimos.hardware.sensors.lidar.livox.module import Mid360
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.modules import G1HighLevel, G1Joints

G1_USD = UsdModel.from_file(Path(__file__).parent.parent / "assets" / "g1.usda")
# The Mid-360 on Unitree's onboard subnet.
G1_LIDAR_IP = "192.168.123.120"

unitree_g1 = autoconnect(
    HardwareModule.blueprint(usd=G1_USD),
    ChoiceAtom(
        name="Controller",
        default="high_level",
        choices={
            "high_level": G1HighLevel.blueprint(imu_frame_id=G1_USD.root_link),
            "joints": G1Joints.blueprint(imu_frame_id=G1_USD.root_link),
        },
    ),
    Mid360.blueprint(lidar_ip=G1_LIDAR_IP),
)

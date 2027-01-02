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

"""The Dex1 description, shared by the hardware driver and sim2."""

from pathlib import Path

from dimos.robot.assets.model import RobotModel, UsdModel

ASSETS = Path(__file__).with_name("assets")
DEX1_USD = UsdModel.from_file(ASSETS / "dex1.usda")
FINGER_NAMES = ("finger_1", "finger_2")
# The connection contract uses the same two prismatic coordinates as the USD.
# Only finger_1 is commanded; the single motor mechanically couples finger_2.
DEX1_MODEL = RobotModel.from_urdf_string(
    '<robot name="dex1"><link name="base"/>'
    + "".join(
        f'<link name="{name}"/><joint name="{name}" type="prismatic">'
        f'<parent link="base"/><child link="{name}"/><axis xyz="0 {sign} 0"/>'
        '<limit lower="-0.02" upper="0.0245" effort="20" velocity="0.2"/>'
        "</joint>"
        for name, sign in zip(FINGER_NAMES, (-1, 1), strict=True)
    )
    + "</robot>"
)

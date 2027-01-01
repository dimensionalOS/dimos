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

"""The example world's USD and the frames that accept attached hardware."""

from functools import cached_property
from pathlib import Path

from dimos.core.stream import In
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig, Mounts
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import joint_paths


class BasicSceneConfig(HardwareModuleConfig):
    usd: UsdModel = UsdModel.from_file(Path(__file__).parents[1] / "scene.usda")


class BasicScene(HardwareModule):
    config: BasicSceneConfig
    encoder: In[JointState]
    mounts = Mounts(
        *(f"world/assets/base/tool/{kind}_mount" for kind in ("camera", "lidar", "imu"))
    )

    @cached_property
    def _joint_names(self) -> dict[str, str]:
        """The encoder reports world paths. USD forward kinematics uses local joint names."""
        return {path: name for name, path in joint_paths(self.config.usd).items()}

    async def handle_encoder(self, reading: JointState) -> None:
        positions = {
            self._joint_names[path]: value
            for path, value in zip(reading.name, reading.position, strict=True)
        }
        self.tfbuffer.publish(*self.moving_transforms(positions, ts=reading.ts))

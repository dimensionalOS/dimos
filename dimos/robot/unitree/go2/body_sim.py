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


"""A simulated Go2 body: its 12 joints driven by joint commands, its joint states and IMU read off the world, and mounts for a lidar and a camera."""

from pydantic import Field

from dimos.hardware.hardware_module import Mounts
from dimos.packages.sim2.modules.body.module import SimBody, SimBodyConfig
from dimos.robot.assets.model import UsdModel
from dimos.utils.data import get_data

# Its root link: the prim the real Go2's base_link is.
GO2_BODY = "go2/Geometry/base_link"
# Its front camera's mount (x forward), which the lidar bracket sits on as on the real rig.
GO2_CAMERA = f"{GO2_BODY}/camera"
# Its IMU, a site on its root link.
GO2_IMU = f"{GO2_BODY}/imu"

GO2_JOINT_NAMES = tuple(
    f"go2/{leg}_{part}" for leg in ("FL", "FR", "RL", "RR") for part in ("hip", "thigh", "calf")
)


class Go2BodySimConfig(SimBodyConfig):
    # The articulated Go2: its lidar and camera mounts (each x forward) and its IMU are Isaac Sim site prims of its USD.
    usd: UsdModel = Field(
        default_factory=lambda: UsdModel.from_file(
            get_data("8f8c37ba2b87348bcedda9a7f85f33e5/go2_sim_usd") / "go2.usda"
        )
    )
    joint_names: tuple[str, ...] = GO2_JOINT_NAMES
    imu_site: str | None = GO2_IMU
    tf_frames_local: dict[str, str] = {"base_link": GO2_BODY}


class Go2BodySim(SimBody):
    """A Go2 body in a simulated world, held at its USD's standing pose until a joint command comes."""

    config: Go2BodySimConfig
    mounts = Mounts(f"{GO2_CAMERA}/lidar", GO2_CAMERA)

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

from pathlib import Path

from dimos.core.hardware_module import Mounts
from dimos.robot.assets.model import UsdModel

M20_USD = UsdModel.from_file(Path(__file__).parent / "assets" / "m20.usda")
BASE = "M20/base_link"
# Where the M20's own sensors mount: the Airys at each end, the cameras, and the body IMU's site.
M20_MOUNTS = Mounts(
    f"{BASE}/front_lidar",
    f"{BASE}/rear_lidar",
    f"{BASE}/front_camera",
    f"{BASE}/rear_camera",
    imu=f"{BASE}/imu_site",
)


def m20_drives() -> dict[str, tuple[float, float, float]]:
    """Each joint -> (stiffness, damping, target): the gains and standing pose the M20 policy runs on."""
    from dimos.simulation.m20_sim.policy import M20Policy

    return {
        joint: (float(kp), float(kd), float(target))
        for joint, kp, kd, target in zip(
            M20Policy.joint_names, M20Policy.kp, M20Policy.kd, M20Policy.default_pose, strict=True
        )
    }

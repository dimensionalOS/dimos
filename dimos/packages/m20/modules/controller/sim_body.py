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
"""A simulated M20 body: its 16 motors driven by joint commands, its joint states read off the world, and the mounts its Airys, cameras and Yesense IMU ride on."""

from pydantic import Field

from dimos.packages.m20.utils.policy import M20_POLICY_JOINTS, M20Policy
from dimos.packages.m20.utils.usd import M20_BODY, M20_MOUNTS, m20_usd
from dimos.packages.sim2.modules.body.module import SimBody, SimBodyConfig
from dimos.robot.assets.model import UsdModel


class M20BodySimConfig(SimBodyConfig):
    usd: UsdModel = Field(default_factory=m20_usd)
    joint_names: tuple[str, ...] = tuple(f"m20/{joint}" for joint in M20_POLICY_JOINTS)
    # The policy's gains, as its motors run them: the legs held to a position, the wheels to a velocity.
    kp: tuple[float, ...] | None = tuple(M20Policy.kp)
    kd: tuple[float, ...] | None = tuple(M20Policy.kd)
    tf_frames_local: dict[str, str] = {"base_link": M20_BODY}


class M20BodySim(SimBody):
    """An M20 body in a simulated world, held at its USD's pose until a joint command comes; the M20Walker beside it keeps it up."""

    config: M20BodySimConfig
    mounts = M20_MOUNTS

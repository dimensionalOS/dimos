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
"""The M20's USD tree under the body dimSLAM tracks: its controller (a HardwareModule) publishes its USD from its top frame down, which odometry, an estimate, must hold."""

from functools import cached_property

import numpy as np
from numpy.typing import NDArray

from dimos.core.stream import In
from dimos.core.tf_module import TfModule, TfModuleConfig
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.packages.m20.utils.constants import BASE_FRAME
from dimos.packages.m20.utils.usd import M20_BODY, m20_usd
from dimos.utils.usd_utils.frames import usd_frame_pose


class M20BodyTfConfig(TfModuleConfig):
    # body: the frame odometry tracks; robot: the M20 USD's top frame, the controller's root on tf.
    tf_frames_local: dict[str, str] = {"body": BASE_FRAME, "robot": M20_BODY.partition("/")[0]}
    tf_edges: list[tuple[str, str]] = [("body", "robot")]


class M20BodyTf(TfModule):
    """Puts the M20 USD's top frame under the tracked body at each odometry reading, where the USD has its body link."""

    config: M20BodyTfConfig
    odometry: In[Odometry]

    @cached_property
    def _robot_in_body(self) -> NDArray[np.float64]:
        usd = m20_usd()
        top, body = (
            usd_frame_pose(usd.usd, frame, usd.asset_root) for frame in (usd.top_frame, M20_BODY)
        )
        return np.asarray(np.linalg.inv(np.linalg.inv(top) @ body), dtype=np.float64)

    async def handle_odometry(self, odometry: Odometry) -> None:
        self.tfbuffer.publish(
            Transform.from_matrix(
                self._robot_in_body,
                ts=odometry.ts,
                frame_id=self.frame.body,
                child_frame_id=self.frame.robot,
            )
        )

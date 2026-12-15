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

"""The overhead D405 on tf, where the rig calibration measured it.

The camera publishes only its own subtree, on its own stream, so nothing places it
in the world. This edge does, from the calibration's camera pose in the rig, which
is the world the planner puts the arm links in.
"""

import json

from pydantic import Field

from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.protocol.tf.static_tf_publisher import StaticTfPublisher, StaticTfPublisherConfig
from dimos.robot.manipulators.dual_openyam.model import DUAL_OPENYAM_CALIBRATION_PATH

OVERHEAD_CAMERA_FRAME = "overhead/camera_color_optical_frame"


def overhead_camera_transform() -> Transform:
    """world -> the overhead D405's colour optical frame, from the rig calibration."""
    pose = json.loads(DUAL_OPENYAM_CALIBRATION_PATH.read_text())["overhead_camera"]["camera_in_rig"]
    return Transform(
        translation=Vector3(*pose["xyz_m"]),
        rotation=Quaternion(*pose["quat_xyzw"]),
        frame_id="world",
        child_frame_id=OVERHEAD_CAMERA_FRAME,
    )


class OverheadCameraTfConfig(StaticTfPublisherConfig):
    publish_hz: float = Field(default=10.0, gt=0.0)


class OverheadCameraTf(StaticTfPublisher):
    """Publishes the overhead D405's calibrated pose onto tf on a fixed interval."""

    config: OverheadCameraTfConfig

    def transforms(self) -> list[Transform]:
        return [overhead_camera_transform()]

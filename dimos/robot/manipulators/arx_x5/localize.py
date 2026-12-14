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

"""Localize on the X5 rig's three RGB cameras: the planner's object memory for the robot API.

``X5Localize`` is ManipulationLocalize on the head and wrist cameras' pictures and
``CameraInfo`` (the connection's ``<camera>_image`` and ``<camera>_camera_info``), posed by
the tf ManipulationModule publishes. The rig has no depth, so it measures objects from their
silhouettes (``geometry=RgbLocalizeConfig(...)``) with SAM 3, and its objects are planner
boxes (``object_obstacles``). The arms' own pixels are blind (``self_mask``):
ManipulationModule puts every arm link on tf, so the arms are drawn as they stood for each
picture. The robot-use module remembers what the agent measures here and takes the object a
move goes to out of the planner, so the grasp target is never an obstacle to its own pick.
Add ``x5_localize()`` to the stack to give the planner the objects.
"""

from __future__ import annotations

from typing import Any

from dimos.core.stream import In
from dimos.manipulation.manipulation_localize import ManipulationLocalize
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.perception.localize.module import LocalizeCamera
from dimos.perception.localize.rgb import RgbLocalizeConfig
from dimos.robot.manipulators.arx_x5.cameras import x5_cameras
from dimos.robot.manipulators.arx_x5.self_mask import x5_self_mask
from dimos.simulation.robodojo.rig import ROBODOJO_RIG, STEP_S, RoboDojoRig


class X5Localize(ManipulationLocalize):
    """ManipulationLocalize on the X5 rig's head and wrist cameras."""

    cam_head_image: In[Image]
    cam_head_camera_info: In[CameraInfo]
    cam_left_wrist_image: In[Image]
    cam_left_wrist_camera_info: In[CameraInfo]
    cam_right_wrist_image: In[Image]
    cam_right_wrist_camera_info: In[CameraInfo]


def x5_localize(rig: RoboDojoRig = ROBODOJO_RIG, **overrides: Any) -> Any:
    """``X5Localize`` for the rig: RGB only, SAM 3, the arms masked out, objects resting on
    the table as planner boxes.

    Args:
        rig: The rig (its table height).
        overrides: Other ManipulationLocalize settings.
    """
    cameras = x5_cameras(rig)
    settings: dict[str, Any] = {
        "geometry": RgbLocalizeConfig(
            support_z=rig.table_z,
            # A pose from another step never stands in.
            tf_tolerance_s=STEP_S / 2,
            overview_camera=cameras["cam_head"].frame,
            self_mask=x5_self_mask(),
        ),
        "cameras": [
            LocalizeCamera(color=f"{name}_image", info=f"{name}_camera_info") for name in cameras
        ],
        "embedder": "none",
        "detector": "sam3",
        "segmenter": "none",
        "world_frame": "world",
        "object_obstacles": True,
    }
    settings.update(overrides)
    return X5Localize.blueprint(**settings)

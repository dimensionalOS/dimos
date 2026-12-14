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

"""Where the rig's two X5 arms appear in its pictures: their links on tf, for a self-mask.

ManipulationModule publishes every arm link in the world at each joint reading when its
model's ``tf_extra_links`` holds :data:`X5_SELF_MASK_LINKS` (which includes the wrist
cameras' ``link6``). The planning model has no finger joints, so the fingers are posed from
the measured gripper joint (:func:`x5_finger_tf_joints`, ``tf_measured_joints``; the second
finger mimics the first). A self-mask (:func:`x5_self_mask`, ``LinkHulls``) then draws the
arms from tf.
"""

from __future__ import annotations

from dimos.perception.localize.self_mask import SelfMaskConfig
from dimos.robot.manipulators.arx_x5.config import (
    SIDES,
    X5_GRIPPER_JOINT,
    X5_LINKS,
    X5_URDF,
    x5_frame,
)

#: Every link of both arms with a visual mesh, by its name in the two-arm model and tf.
X5_SELF_MASK_LINKS = tuple(x5_frame(side, link) for side in SIDES for link in X5_LINKS)


def x5_finger_tf_joints(robot: str | None = None) -> dict[str, str]:
    """Each arm's gripper joint by the joint-state name that measures it
    (``tf_measured_joints``); the second finger mimics it.

    Args:
        robot: The robot's name in the coordinator (``x5`` reads ``x5/left_joint7``).
    """
    prefix = f"{robot}/" if robot else ""
    return {
        x5_frame(side, X5_GRIPPER_JOINT): f"{prefix}{x5_frame(side, X5_GRIPPER_JOINT)}"
        for side in SIDES
    }


def x5_self_mask(pad_px: int = 3) -> SelfMaskConfig:
    """Both arms' links as a self-mask, posed by the tf ManipulationModule publishes."""
    return SelfMaskConfig(
        urdf=X5_URDF,
        prefixes=[f"{side}_" for side in SIDES],
        pad_px=pad_px,
    )
